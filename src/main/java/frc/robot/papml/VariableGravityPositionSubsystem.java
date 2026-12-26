package frc.robot.papml;

import java.lang.StackWalker.Option;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleFunction;
import java.util.function.DoubleSupplier;

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.papml.CharacterizationConstraints.PIDGetToSettledPositionMode;
import frc.robot.papml.CharacterizationConstraints.RangeConstraints;
import frc.robot.papml.abstraction.motor.Motor;

public class VariableGravityPositionSubsystem extends SmartSubsystem {
    protected ArmFeedforward feedforward;
    protected CharacterizationRoutine routine;
    protected boolean stopPIDWhileGoingToSettledPosition;
    ArmMotor motor;

    public VariableGravityPositionSubsystem(String name, Motor motor, double accuracyThreshold, int oscillationLimit,
            CharacterizationConstraints constraints, double gearRatio, double targetPositionForPIDTuning) {
        super(name, motor, accuracyThreshold, oscillationLimit, constraints);
        this.motor = new ArmMotor(motor, gearRatio);
        samples = new FFCharacterizationSamples(FFCharacterizationSamples.GravityMode.COSINE);
        FFConstants FFconstants = FFConstants.getFFFromPreferences(name);
        feedforward = new ArmFeedforward(FFconstants.kS, FFconstants.kG, FFconstants.kV, FFconstants.kA);
        this.routine = new CharacterizationRoutine(samples, constraints, motor);
        this.debouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
        initializeSearchAlgorithms(targetPositionForPIDTuning);
        initializeSmartDashboard();
    }

    public VariableGravityPositionSubsystem withOffsetFromPreferences() {
        motor.setOffsetRadians(Preferences.getDouble(name + "/Offset", 0));
        return this;
    }

    // for arms using absolute encoder, get value from the run into hard stop
    // calibration command
    public void setOffsetRadians(double offset) {
        motor.setOffsetRadians(offset);
    }

    private Command runIntoHardStopCalibration(double voltage, double stoppedVelocityThreshold, Runnable offsetSetter,
            boolean setOffset) {
                ControlMode[] tempMode = new ControlMode[1];
        if (mode == ControlMode.DISABLED)
            return Commands.none();
        return Commands.runOnce(() -> {
             tempMode[0] = mode;
            mode = ControlMode.CALIBRATING_FF;
        })
                .andThen(Commands.run(() -> {
                    motor.getMotor().setVoltage(voltage);
                }, this)).until(() -> Math.abs(motor.getVelocityInRadiansPerSecond()) > stoppedVelocityThreshold)
                .andThen(Commands
                        .waitUntil(() -> Math.abs(motor.getVelocityInRadiansPerSecond()) < stoppedVelocityThreshold))
                .andThen(Commands.waitSeconds(0.5))
                .andThen(Commands.runOnce(() -> {
                    if (setOffset) {
                        offsetSetter.run();
                        SmartDashboard.putNumber(name + "/Offset", motor.offsetRadians);
                        Preferences.setDouble(name + "/Offset", motor.offsetRadians);
                    }
                    motor.getMotor().setVoltage(0);

                })).withTimeout(5)
                .finallyDo(() -> {
                    motor.getMotor().setVoltage(0);
                    mode = tempMode[0];
                });
    }

    public Command runIntoHardStopCalibrationDegrees(double voltage, double stoppedVelocityThreshold,
            double degreesAtHardStop, boolean setOffset) {
        return runIntoHardStopCalibration(voltage, stoppedVelocityThreshold, () -> {
            motor.setOffsetFromCurrentDegrees(degreesAtHardStop);
        }, setOffset);
    }

    public Command runIntoHardStopCalibrationRadians(double voltage, double stoppedVelocityThreshold,
            double radiansAtHardStop, boolean setOffset) {
        return runIntoHardStopCalibration(voltage, stoppedVelocityThreshold, () -> {
            motor.setOffsetFromCurrentRadians(radiansAtHardStop);
        }, setOffset);
    }

    public Command runIntoHardStopCalibrationRotations(double voltage, double stoppedVelocityThreshold,
            double rotationsAtHardStop, boolean setOffset) {
        return runIntoHardStopCalibration(voltage, stoppedVelocityThreshold, () -> {
            motor.setOffsetFromCurrentRotations(rotationsAtHardStop);
        }, setOffset);
    }

    public Command tuneFFWithEquilibriumTest(Optional<DoubleSupplier> oppositeDirectionCorrectionIncremenetOptional,
            boolean towardMinFirst) {
        return Commands.runOnce(() -> mode = ControlMode.CALIBRATING_FF)
                .andThen(towardMinFirst
                        ? routine.runEquilibriumRoutineTowardMinFirst(this, () -> motor.getAngleInRadians(),
                                () -> motor.getVelocityInRadiansPerSecond(),
                                oppositeDirectionCorrectionIncremenetOptional)
                        : routine.runEquilibriumRoutineTowardMaxFirst(this, () -> motor.getAngleInRadians(),
                                () -> motor.getVelocityInRadiansPerSecond(),
                                oppositeDirectionCorrectionIncremenetOptional))
                .finallyDo(() -> mode = ControlMode.NORMAL);
    }

    @Override
    protected SearchAlgorithm createSearchAlgorithm(DoubleConsumer setConstant, String constantName, double target) {
        AtomicBoolean reachedCalibrationTarget = new AtomicBoolean(false);
        DoubleFunction<Command> test = (double constant) -> Commands.sequence(
                Commands.runOnce(() -> {
                    if (constraints.pidGetToSettledPositionMode == PIDGetToSettledPositionMode.RUN_INTO_HARD_STOP
                            && !constraints.hardStopConstraints.isPresent()) {
                        throw new IllegalStateException(
                                "Hard stop constraints must be present for RUN_INTO_HARD_STOP mode");
                    }
                    setTargetPosition(constraints.settledPositionForPID); // set to settled position
                    reachedCalibrationTarget.set(false);
                    resetOscillationTracking();
                    lastTime = constraints.maxSettleTime;
                    currentTime = constraints.maxSettleTime;
                }),
                // Commands.waitUntil(
                // () -> Math.abs(motor.getAngleInRadians() - constraints.settledPositionForPID)
                // < accuracyThreshold),
                getGoToSettledPositionCommand(constraints.pidGetToSettledPositionMode),
                Commands.runOnce(
                        () -> {
                            setConstant.accept(constant);
                            setTargetPosition(target);
                            timer.restart();
                            debouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
                        }),
                Commands.waitUntil(
                        () -> {
                            if (!isWithinOscillationLimit()) {
                                return true;
                            }
                            reachedCalibrationTarget.set(isPositionSettled());
                            return reachedCalibrationTarget.get();
                        }).withTimeout(constraints.maxSettleTime),
                Commands.runOnce(
                        () -> {
                            lastTime = currentTime;
                            currentTime = reachedCalibrationTarget.get() ? timer.get() : constraints.maxSettleTime;
                            setTargetPosition(constraints.settledPositionForPID); // set to minimum not zero
                            motor.getMotor().stop();
                        }));
        BooleanSupplier isValid = () -> {
            return currentTime < lastTime;
        };

        return new SearchAlgorithm(
                0.000005,
                0.00001,
                test,
                isValid,
                10.0,
                constantName);
    }

    private Command getGoToSettledPositionCommand(PIDGetToSettledPositionMode pidGetToSettledPositionMode) {
        if (pidGetToSettledPositionMode == PIDGetToSettledPositionMode.GRAVITY) {
            return Commands.runOnce(() -> {
                stopPIDWhileGoingToSettledPosition = true;
            }).andThen(Commands.waitUntil(
                    () -> Math.abs(motor.getAngleInRadians() - constraints.settledPositionForPID) < accuracyThreshold))
                    .finallyDo(() -> {
                        stopPIDWhileGoingToSettledPosition = false;
                    });
        } else if (pidGetToSettledPositionMode == PIDGetToSettledPositionMode.RUN_INTO_HARD_STOP) {
            return Commands.runOnce(() -> {
                stopPIDWhileGoingToSettledPosition = true;
            })
                    .andThen(runIntoHardStopCalibrationRadians(constraints.hardStopConstraints.get().voltage,
                            constraints.hardStopConstraints.get().stoppedVelocityThreshold,
                            constraints.settledPositionForPID, constraints.hardStopConstraints.get().updateOffset))
                    .finallyDo(() -> {
                        stopPIDWhileGoingToSettledPosition = false;
                    });
        } else {
            return Commands.none();
        }
    }

    @Override
    void setFFWithPreferences() {
        FFConstants coeffs = FFConstants.getFFFromPreferences(name);
        feedforward = new ArmFeedforward(coeffs.kS, coeffs.kG, coeffs.kV, coeffs.kA);
    }

    // figure out later what to do with optional
    @Override
    Command calculateFFGains() {
        if (mode == ControlMode.DISABLED)
            return Commands.none();

        return Commands.runOnce(() -> mode = ControlMode.CALIBRATING_FF, this)
                .andThen(routine.runEquilibriumRoutineTowardMinFirst(this, () -> motor.getAngleInRadians(),
                        () -> motor.getVelocityInRadiansPerSecond(), Optional.empty()))
                .finallyDo(() -> mode = ControlMode.NORMAL);
    }

    @Override
    Command calculatePIDGains() {
        if (mode == ControlMode.DISABLED)
            return Commands.none();
        return Commands.sequence(
                Commands.runOnce(() -> mode = ControlMode.CALIBRATING_PID, this),
                // setTargetRPMCmd(targetRPMForCalibration),
                searchAlgorithmForkP.findOptimal(this)).finallyDo(() -> mode = ControlMode.NORMAL);
    }

    @Override
    double getVoltageFromPIDF() {
        return pid.calculate(motor.getAngleInRadians(), target) + feedforward.calculate(motor.getAngleInRadians(), 0);
    }

    public Command regressSamples(boolean calculatekGOnly) {
        return super.regressSamples(false, true, calculatekGOnly);
    }

    private class ArmMotor {
        private final Motor motor;
        private final double gearRatio;
        private double offsetRadians;

        ArmMotor(Motor motor, double gearRatio) {
            this.motor = motor;
            this.gearRatio = gearRatio;
        }

        public void setOffsetRadians(double offset) {
            this.offsetRadians = offset;
        }

        public void setOffsetFromCurrentRadians(double currAngle) {
            this.offsetRadians = currAngle - motor.getPosition() * 2 * Math.PI / gearRatio;
        }

        public void setOffsetFromCurrentRotations(double currAngle) {
            this.setOffsetFromCurrentRadians(currAngle * 2 * Math.PI);
        }

        public void setOffsetFromCurrentDegrees(double currAngle) {
            this.setOffsetFromCurrentRadians(currAngle / 360 * 2 * Math.PI);
        }

        public double getAngleInRadians() {
            return motor.getPosition() * 2 * Math.PI / gearRatio + offsetRadians;
        }

        public double getVelocityInRadiansPerSecond() {
            return motor.getVelocity() / 60 * 2 * Math.PI / gearRatio;
        }

        public Motor getMotor() {
            return motor;
        }
    }

    public void setTargetPosition(double target) {
        this.target = target;
        SmartDashboard.putNumber(name + "/TargetPosition", target);
    }

    public Command setTargetPositionCmd(double target) {
        return Commands.runOnce(() -> {
            setTargetPosition(target);
        }, this);
    }

    protected boolean isPositionSettled() {
        return debouncer.calculate(
                Math.abs(motor.getAngleInRadians() - target) < accuracyThreshold);
    }

    @Override
    protected void publishTelemetry() {
        super.publishTelemetry();
        routine.publishTelemetry(name);
        searchAlgorithmForkP.publishTelemetry(this);
        SmartDashboard.putNumber(name + "/CurrentPosition", motor.getAngleInRadians());
        SmartDashboard.putNumber(name + "/CurrentPositionDegrees", motor.getAngleInRadians() * 180 / Math.PI);
        SmartDashboard.putNumber(name + "/AutoTune/Samples", samples.getSamples().size());

        SmartDashboard.putNumber(name + "/AppliedVoltage", motor.getMotor().getVoltage());
        SmartDashboard.putNumber(name + "/FeedforwardVoltage",
                feedforward.calculate(motor.getAngleInRadians(), 0));

    }

    @Override
    protected double getCurrentValue() {
        return motor.getAngleInRadians();
    }

    @Override
    public void runPID() {
        if (mode == ControlMode.CALIBRATING_PID && stopPIDWhileGoingToSettledPosition) {
            return;
        }
        super.runPID();
    }
}
