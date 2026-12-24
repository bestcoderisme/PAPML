package frc.robot.papml;

import java.lang.reflect.Array;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.Optional;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.controls.VelocityVoltage;

import edu.wpi.first.math.Pair;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.papml.abstraction.motor.Motor;

public class CharacterizationRoutine {
    private FFCharacterizationSamples samples;
    private CharacterizationConstraints constraints;
    private Timer timer;
    private Motor motor;
    private double curVoltage;
    private Debouncer velocityDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
    private Debouncer accelerationDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
    private double firstMovementCurrentAmps = Double.NaN;
    private boolean firstMovementDetected;
    private double firstMovementVoltage = Double.NaN;
    private ArrayList<voltageVelocityCurrentTriple> movementSamples = new ArrayList<>();
    private ArrayList<voltageVelocityCurrentTriple> velocityDiagnosticSamples = new ArrayList<>();
    private ArrayList<voltagePositionCurrentTriple> positionDiagnosticSamples = new ArrayList<>();

    public CharacterizationRoutine(FFCharacterizationSamples samples, CharacterizationConstraints constraints,
            Motor motor) {
        this.samples = samples;
        this.constraints = constraints;
        this.timer = new Timer();
        this.motor = motor;
    }

    public Command quasistaticRoutine(SmartSubsystem subsystem, boolean inReverse) {

        return Commands.sequence(
                waitTillStopped(subsystem),
                Commands.runOnce(() -> {
                    timer.restart();
                    velocityDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
                    accelerationDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
                    curVoltage = 0;
                }),

                Commands.run(() -> {
                    double time = timer.get();

                    if (!inReverse) {
                        curVoltage = time * constraints.quasistaticRampRate;
                    } else {
                        curVoltage = -time * constraints.quasistaticRampRate;
                    }

                    motor.setVoltage(curVoltage);

                    samples.addSample(
                            time,
                            motor.getPosition(),
                            motor.getVelocity(),
                            curVoltage);

                }, subsystem)
                        .until(() -> timer.hasElapsed(constraints.timeLimit)
                                || Math.abs(motor.getVelocity()) >= constraints.maxVelocity
                                || Math.abs(curVoltage) >= constraints.maxVoltage),

                Commands.runOnce(() -> {
                    motor.setVoltage(0);
                    timer.stop();
                }))
                .finallyDo(() -> {
                    motor.setVoltage(0);
                    timer.stop();
                });
    }

    public Command waitTillStopped(SmartSubsystem subsystem) {
        return Commands.runOnce(() -> velocityDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising))
                .andThen(Commands.run(() -> {
                    motor.setVoltage(0);
                }, subsystem)
                        .until(() -> velocitySettled()));
    }

    public Command dynamicRoutine(SmartSubsystem subsystem, boolean inReverse) {

        return Commands.sequence(
                waitTillStopped(subsystem),
                Commands.runOnce(() -> {
                    timer.restart();
                    velocityDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
                    accelerationDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
                }),

                Commands.run(() -> {

                    motor.setVoltage(inReverse ? -constraints.dynamicVoltage : constraints.dynamicVoltage);

                    double time = timer.get();

                    samples.addSample(
                            time,
                            motor.getPosition(),
                            motor.getVelocity(),
                            inReverse ? -constraints.dynamicVoltage : constraints.dynamicVoltage);

                }, subsystem)
                        .until(() -> timer.hasElapsed(constraints.timeLimit)
                                || Math.abs(motor.getVelocity()) >= constraints.maxVelocity
                                || accelerationSettled() // add another stop condition acceleration
                        ),

                Commands.runOnce(() -> {
                    motor.setVoltage(0);
                    timer.stop();
                }))
                .finallyDo(() -> {
                    motor.setVoltage(0);
                    timer.stop();
                });
    }

    public Command firstMovementRoutine(SmartSubsystem subsystem, boolean usePeakCurrentDetection) {

        return Commands.sequence(
                waitTillStopped(subsystem),

                Commands.runOnce(() -> {
                    curVoltage = 0;
                    firstMovementCurrentAmps = Double.NaN;
                    firstMovementVoltage = Double.NaN;
                    firstMovementDetected = false;
                    movementSamples.clear();

                    SmartDashboard.putBoolean(
                            subsystem.name + "/FirstMovement/Detected", false);
                }),

                Commands.run(() -> {
                    double velocityRPM = Math.abs(motor.getVelocity());

                    if (velocityRPM > constraints.velocityThreshold) {
                        if (movementSamples.isEmpty()) {
                            throw new IllegalStateException(
                                    "No movement samples collected before first movement detected");
                        }
                        if (usePeakCurrentDetection) {
                            // firstMovementCurrentAmps = motor.getCurrent();
                            // firstMovementVoltage = curVoltage;
                            voltageVelocityCurrentTriple peakSample = Collections.max(movementSamples,
                                    Comparator.comparingDouble(sample -> Math.abs(sample.current())));
                            firstMovementCurrentAmps = peakSample.current();
                            firstMovementVoltage = peakSample.voltage();
                            firstMovementDetected = true;

                            SmartDashboard.putNumber(
                                    subsystem.name + "/FirstMovement/Final/Current",
                                    firstMovementCurrentAmps);

                            SmartDashboard.putBoolean(
                                    subsystem.name + "/FirstMovement/Final/Detected", true);
                            SmartDashboard.putNumber(
                                    subsystem.name + "/FirstMovement/Final/Voltage",
                                    firstMovementVoltage);
                        } else {
                            voltageVelocityCurrentTriple firstMovementSample = movementSamples
                                    .get(movementSamples.size() - 1);
                            firstMovementCurrentAmps = firstMovementSample.current();
                            firstMovementVoltage = firstMovementSample.voltage();
                            firstMovementDetected = true;

                            SmartDashboard.putNumber(
                                    subsystem.name + "/FirstMovement/Final/Current",
                                    firstMovementCurrentAmps);

                            SmartDashboard.putBoolean(
                                    subsystem.name + "/FirstMovement/Final/Detected", true);
                            SmartDashboard.putNumber(
                                    subsystem.name + "/FirstMovement/Final/Voltage",
                                    firstMovementVoltage);
                        }

                        motor.stop();
                        return;
                    }

                    movementSamples
                            .add(new voltageVelocityCurrentTriple(curVoltage, motor.getVelocity(), motor.getCurrent()));

                    curVoltage += constraints.firstMovementRampRate;

                    if (Math.abs(curVoltage) > constraints.maxVoltage) {
                        throw new IllegalStateException(
                                "Maximum voltage exceeded during first movement characterization");
                    }

                    motor.setVoltage(curVoltage);

                    SmartDashboard.putNumber(
                            subsystem.name + "/FirstMovement/Voltage", curVoltage);

                    SmartDashboard.putNumber(
                            subsystem.name + "/FirstMovement/Velocity", velocityRPM);

                    SmartDashboard.putNumber(
                            subsystem.name + "/FirstMovement/Current", motor.getCurrent());

                }, subsystem).until(() -> firstMovementDetected)

        ).finallyDo(interrupted -> motor.stop());
    }

    public Command equilibriumRoutine(SmartSubsystem subsystem, DoubleSupplier getAngleInRadians, DoubleSupplier getVelocityInRadiansPerSecond, boolean inReverse,
            double startVoltage, boolean waitTillStopped, boolean towardMax, Optional<DoubleSupplier> oppositeDirectionCorrectionIncremenetOptional) {
        int direction = inReverse ? -1 : 1;
        return Commands.sequence(
                waitTillStopped ? waitTillStopped(subsystem) : Commands.none(),
                Commands.runOnce(() -> {
                    // timer.restart();
                    velocityDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
                    accelerationDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
                    curVoltage = startVoltage;
                    motor.setVoltage(curVoltage);
                }),

                Commands.repeatingSequence(
                        Commands.run(() -> {
                            if(oppositeDirectionCorrectionIncremenetOptional.isPresent() && Math.signum(getVelocityInRadiansPerSecond.getAsDouble()) == -direction) {
                                curVoltage += Math.abs(oppositeDirectionCorrectionIncremenetOptional.get().getAsDouble()) * direction;
                                motor.setVoltage(curVoltage);
                            }
                            double time = timer.get();

                            samples.addSample(
                                    time,
                                    getAngleInRadians.getAsDouble(),
                                    getVelocityInRadiansPerSecond.getAsDouble(),
                                    curVoltage);
                        }).until(() -> velocitySettled()),
                        Commands.runOnce(() -> {

                            curVoltage += constraints.equilibriumRampRate * direction;
                            motor.setVoltage(curVoltage);
                        }, subsystem))
                        .until(() -> timer.hasElapsed(constraints.timeLimit)
                                || Math.abs(motor.getVelocity()) >= constraints.maxVelocity
                                || Math.abs(curVoltage) >= constraints.maxVoltage
                                || (towardMax ? getAngleInRadians.getAsDouble() >= constraints.rangeConstraints.maxPosition
                                : getAngleInRadians.getAsDouble() <= constraints.rangeConstraints.minPosition)
                        // || settled() //add another stop condition acceleration
                        )
        // ,

        // Commands.runOnce(() -> {
        // motor.setVoltage(0);
        // timer.stop();
        // }))
        // .finallyDo(() -> {
        // motor.setVoltage(0);
        // timer.stop();
        // }
        );
    }

    public Command runEquilibriumRoutineTowardMaxFirst(SmartSubsystem subsystem, DoubleSupplier getAngleInRadians, DoubleSupplier getVelocity, Optional<DoubleSupplier> oppositeDirectionCorrectionIncremenetOptional) {
        return Commands.sequence(
            Commands.runOnce(() -> timer.restart()),
                equilibriumRoutine(subsystem, getAngleInRadians, getVelocity, false, 0, true, true, oppositeDirectionCorrectionIncremenetOptional),
                equilibriumRoutine(subsystem, getAngleInRadians, getVelocity, true, curVoltage, false, false, oppositeDirectionCorrectionIncremenetOptional))
                .finallyDo(() -> {
                    motor.setVoltage(0);
                    timer.stop();
                });
    }

    public Command runEquilibriumRoutineTowardMinFirst(SmartSubsystem subsystem, DoubleSupplier getAngleInRadians, DoubleSupplier getVelocity, Optional<DoubleSupplier> oppositeDirectionCorrectionIncremenetOptional) {
        return Commands.sequence(
                Commands.runOnce(() -> timer.restart()),
                equilibriumRoutine(subsystem, getAngleInRadians, getVelocity, true, 0, true, false, oppositeDirectionCorrectionIncremenetOptional),
                equilibriumRoutine(subsystem, getAngleInRadians, getVelocity, false, curVoltage, false, true, oppositeDirectionCorrectionIncremenetOptional))
                .finallyDo(() -> {
                    motor.setVoltage(0);
                    timer.stop();
                });
    }

    public Command runFullRoutine(SmartSubsystem subsystem) {
        return Commands.sequence(
                quasistaticRoutine(subsystem, false),
                dynamicRoutine(subsystem, false),
                quasistaticRoutine(subsystem, true),
                dynamicRoutine(subsystem, true));
    }

    public Command diagnoseVelocitySubsystem(SmartSubsystem subsystem, Runnable setVelocity,
            Runnable setVelocityToSafeEnding, double durationSeconds) {
        return Commands.sequence(
                Commands.runOnce(
                        () -> {
                            if (durationSeconds <= 0) {
                                throw new IllegalArgumentException("durationSeconds must be greater than 0");
                            }
                            velocityDiagnosticSamples.clear();
                            setVelocity.run();
                            timer.restart();
                        }),
                Commands.run(() -> {
                    velocityDiagnosticSamples.add(new voltageVelocityCurrentTriple(
                            motor.getVoltage(),
                            motor.getVelocity(),
                            motor.getCurrent()));
                    SmartDashboard.putNumber(subsystem.name + "/Diagnostic/Voltage", motor.getVoltage());
                    SmartDashboard.putNumber(subsystem.name + "/Diagnostic/Velocity", motor.getVelocity());
                    SmartDashboard.putNumber(subsystem.name + "/Diagnostic/Current", motor.getCurrent());
                }, subsystem).until(() -> timer.hasElapsed(durationSeconds)))
                .finallyDo((interrupted) -> {
                    setVelocityToSafeEnding.run();
                    timer.stop();
                });
    }

    public Command diagnosePositionSubsystem(SmartSubsystem subsystem, Runnable setPosition,
            Runnable setPositionToSafeEnding, double durationSeconds) {
        return Commands.sequence(
                Commands.runOnce(
                        () -> {
                            if (durationSeconds <= 0) {
                                throw new IllegalArgumentException("durationSeconds must be greater than 0");
                            }
                            positionDiagnosticSamples.clear();
                            setPosition.run();
                            timer.restart();
                        }),
                Commands.run(() -> {
                    positionDiagnosticSamples.add(new voltagePositionCurrentTriple(
                            motor.getVoltage(),
                            motor.getPosition(),
                            motor.getCurrent()));
                    SmartDashboard.putNumber(subsystem.name + "/Diagnostic/Voltage", motor.getVoltage());
                    SmartDashboard.putNumber(subsystem.name + "/Diagnostic/Position", motor.getPosition());
                    SmartDashboard.putNumber(subsystem.name + "/Diagnostic/Current", motor.getCurrent());
                }, subsystem).until(() -> timer.hasElapsed(durationSeconds)))
                .finallyDo((interrupted) -> {
                    setPositionToSafeEnding.run();
                    timer.stop();
                });
    }

    public ArrayList<voltageVelocityCurrentTriple> getDiagnosis() {
        return velocityDiagnosticSamples;
    }

    public ArrayList<voltagePositionCurrentTriple> getPositionDiagnosis() {
        return positionDiagnosticSamples;
    }

    public void publishTelemetry(String name) {
        SmartDashboard.putNumber(name + "/AutoTune/Voltage", curVoltage);
    }

    private double getAcceleration() {
        if (samples.getSamples().size() < 2) {
            return Double.POSITIVE_INFINITY;
        }

        double velocityBefore = samples.getSamples().get(samples.getSamples().size() - 2).velocity;
        double velocityAfter = samples.getSamples().get(samples.getSamples().size() - 1).velocity;
        double timeInterval = samples.getSamples().get(samples.getSamples().size() - 1).time
                - samples.getSamples().get(samples.getSamples().size() - 2).time;

        return (velocityAfter - velocityBefore) / timeInterval;
    }

    private boolean accelerationSettled() {
        return accelerationDebouncer.calculate(Math.abs(getAcceleration()) < constraints.accelerationThreshold);
    }

    private boolean velocitySettled() {
        return velocityDebouncer.calculate(Math.abs(motor.getVelocity()) < constraints.velocityThreshold);
    }

    public double getFirstMovementCurrentAmps() {
        return firstMovementCurrentAmps;
    }

    public double getFirstMovementVoltage() {
        return firstMovementVoltage;
    }

    public boolean wasFirstMovementDetected() {
        return firstMovementDetected;
    }

    public record voltageVelocityCurrentTriple(double voltage, double velocity, double current) {
    }

    public record voltagePositionCurrentTriple(double voltage, double position, double current) {
    }

}