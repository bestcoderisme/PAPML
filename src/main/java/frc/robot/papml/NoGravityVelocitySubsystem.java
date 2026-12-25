package frc.robot.papml;

import java.lang.reflect.Array;
import java.util.ArrayList;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleFunction;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.papml.CharacterizationRoutine.voltageVelocityCurrentTriple;
import frc.robot.papml.FFCharacterizationSamples.GravityMode;
import frc.robot.papml.SmartSubsystem.ControlMode;
import frc.robot.papml.abstraction.motor.Motor;

public class NoGravityVelocitySubsystem extends SmartSubsystem {
    public record NoGravityVelocitySubsystemDiagnosis(
            double targetRPM,
            double averageSteadyStateVelocity,
            double averageSteadyStateVoltage,
            double averageSteadyStateCurrent,
            double peakCurrent,
            double averageSteadyStatePercentError,
            boolean moved) {
    }

    private NoGravityVelocitySubsystemDiagnosis velocityDiagnosis;
    protected SimpleMotorFeedforward feedforward;
    protected CharacterizationRoutine routine;

    public NoGravityVelocitySubsystem(String name, Motor motor, double accuracyThreshold, int oscillationLimit,
            CharacterizationConstraints constraints, double targetRPM, double maxSettleTimeForPIDTuning) {
        super(name, motor, accuracyThreshold, oscillationLimit);
        samples = new FFCharacterizationSamples(GravityMode.NONE);
        FFConstants FFconstants = FFConstants.getFFFromPreferences(name);
        this.feedforward = new SimpleMotorFeedforward(FFconstants.kS, FFconstants.kV, FFconstants.kA);
        this.routine = new CharacterizationRoutine(samples, constraints, motor);

        this.debouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);

        initializeSearchAlgorithms(targetRPM, maxSettleTimeForPIDTuning);
        initializeSmartDashboard();

        // SmartDashboard.putNumber(name+" subsystem kS", feedforward.getKs());
        // SmartDashboard.putNumber(name+" subsystem kV", feedforward.getKv());
        // SmartDashboard.putNumber(name+" subsystem kA", feedforward.getKa());
        // SmartDashboard.putNumber(name+" subsystem kP", pid.getP());
        // SmartDashboard.putNumber(name+" subsystem kI", pid.getI());
        // SmartDashboard.putNumber(name+" subsystem kD", pid.getD());
        // SmartDashboard.putNumber(name+" subsystem targetRPM", targetRPM);
    }
    public NoGravityVelocitySubsystem(String name, Motor motor, double accuracyThreshold, int oscillationLimit,
            CharacterizationConstraints constraints, double targetRPM) {
        super(name, motor, accuracyThreshold, oscillationLimit);
        samples = new FFCharacterizationSamples(GravityMode.NONE);
        FFConstants FFconstants = FFConstants.getFFFromPreferences(name);
        this.feedforward = new SimpleMotorFeedforward(FFconstants.kS, FFconstants.kV, FFconstants.kA);
        this.routine = new CharacterizationRoutine(samples, constraints, motor);

        this.debouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);

        initializeSearchAlgorithms(targetRPM, 3.0);
        initializeSmartDashboard();

        // SmartDashboard.putNumber(name+" subsystem kS", feedforward.getKs());
        // SmartDashboard.putNumber(name+" subsystem kV", feedforward.getKv());
        // SmartDashboard.putNumber(name+" subsystem kA", feedforward.getKa());
        // SmartDashboard.putNumber(name+" subsystem kP", pid.getP());
        // SmartDashboard.putNumber(name+" subsystem kI", pid.getI());
        // SmartDashboard.putNumber(name+" subsystem kD", pid.getD());
        // SmartDashboard.putNumber(name+" subsystem targetRPM", targetRPM);
    }

    @Override
    protected SearchAlgorithm createSearchAlgorithm(DoubleConsumer setConstant, String constantName, double target, double maxSettleTime) {
        AtomicBoolean reachedCalibrationTarget = new AtomicBoolean(false);
        DoubleFunction<Command> test = (double constant) -> Commands.sequence(
                Commands.runOnce(() -> {
                    setTargetRPM(0);
                    reachedCalibrationTarget.set(false);
                    resetOscillationTracking();
                    lastTime = maxSettleTime;
                    currentTime = maxSettleTime;
                }),
                Commands.waitUntil(() -> Math.abs(motor.getVelocity()) < 10),
                Commands.runOnce(
                        () -> {
                            setConstant.accept(constant);
                            setTargetRPM(target);
                            timer.restart();
                            debouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
                        }),
                Commands.waitUntil(
                        () -> {
                            if (!isWithinOscillationLimit()) {
                                return true;
                            }
                            reachedCalibrationTarget.set(isVelocitySettled());
                            return reachedCalibrationTarget.get();
                        }).withTimeout(maxSettleTime),
                Commands.runOnce(
                        () -> {
                            lastTime = currentTime;
                            currentTime = reachedCalibrationTarget.get() ? timer.get() : maxSettleTime;
                            setTargetRPM(0);
                            motor.stop();
                        }));
        BooleanSupplier isValid = () -> {
            return currentTime <= lastTime;
        };

        return new SearchAlgorithm(
                0.000005,
                0.00001,
                test,
                isValid,
                10.0,
                constantName);
    }

    @Override
    public Command calculatePIDGains() {
        if (mode == ControlMode.DISABLED)
            return Commands.none();
        return Commands.sequence(
                Commands.runOnce(() -> mode = ControlMode.CALIBRATING_PID, this),
                // setTargetRPMCmd(targetRPMForCalibration),
                searchAlgorithmForkP.findOptimal(this)).finallyDo(() -> mode = ControlMode.NORMAL);
    }

    @Override
    public Command calculateFFGains() {
        if (mode == ControlMode.DISABLED)
            return Commands.none();
        return Commands.runOnce(() -> mode = ControlMode.CALIBRATING_FF, this)
                // .andThen(routine.quasistaticRoutine(this, false))
                // .andThen(routine.quasistaticRoutine(this, true))
                // .andThen(routine.dynamicRoutine(this, false))
                // .andThen(routine.dynamicRoutine(this, true))
                .andThen(routine.runFullRoutine(this))
                .andThen(regressSamples())
                .finallyDo(() -> mode = ControlMode.NORMAL);
        // return Commands.sequence(
        // routine.runFullRoutine(this),
        // regressSamples()
        // );
    }

    public Command regressSamples() {
        return super.regressSamples(true, false, false);
    }

    public Command runQuasistaticCalibrationCommand(boolean isForward) {
        return Commands.sequence(
                Commands.runOnce(() -> mode = ControlMode.CALIBRATING_FF, this),
                routine.quasistaticRoutine(this, isForward)).finallyDo(() -> mode = ControlMode.NORMAL);
    }

    public Command runDynamicCalibrationCommand(boolean isForward) {
        return Commands.sequence(
                Commands.runOnce(() -> mode = ControlMode.CALIBRATING_FF, this),
                routine.dynamicRoutine(this, isForward)).finallyDo(() -> mode = ControlMode.NORMAL);
    }

    public Command runFirstMovementCalibrationCommand() {
        return Commands.sequence(
                Commands.runOnce(() -> mode = ControlMode.CALIBRATING_FF, this),
                routine.firstMovementRoutine(this, true)).finallyDo(() -> mode = ControlMode.NORMAL);
    }

    protected double getVoltageFromPIDF() {
        return pid.calculate(motor.getEncoder().getVelocity(), target) + feedforward.calculate(target);
    }

    @Override
    void setFFWithPreferences() {
        FFConstants FFconstants = FFConstants.getFFFromPreferences(name);
        feedforward = new SimpleMotorFeedforward(FFconstants.kS, FFconstants.kV, FFconstants.kA);
    }

    public void setTargetRPM(double target) {
        this.target = target;
        SmartDashboard.putNumber(name + "/TargetRPM", target);
    }

    public Command setTargetRPMCmd(double target) {
        return Commands.runOnce(() -> {
            setTargetRPM(target);
        }, this);
    }

    @Override
    public void publishTelemetry() {
        super.publishTelemetry();
        routine.publishTelemetry(name);
        searchAlgorithmForkP.publishTelemetry(this);
        SmartDashboard.putNumber(name + "/CurrentRPM", motor.getVelocity());
        SmartDashboard.putNumber(name + "/AutoTune/Samples", samples.getSamples().size());
    }

    protected boolean isVelocitySettled() {
        return debouncer.calculate(Math.abs(motor.getVelocity() - target) < Math.abs(target) * accuracyThreshold);
    }

    @Override
    protected void backgroundTasks() {
        super.backgroundTasks();
        if (mode == ControlMode.CALIBRATING_PID) {
            checkForOscillation(motor.getVelocity(), target);
            SmartDashboard.putNumber(name + "/AutoTune/Oscillations", oscillations);
        }
    }

    @Override
    protected double getCurrentValue() {
        return motor.getVelocity();
    }

    public Command stop() {
        return Commands.runOnce(() -> {
            setTargetRPM(0);
            motor.stop();
        }, this);
    }

    public Command runDiagnosis(double velocityRPM, double durationSeconds) {
        return gatherDiagnosticData(velocityRPM, durationSeconds).andThen(Commands.runOnce(() -> {
                    ArrayList<CharacterizationRoutine.voltageVelocityCurrentTriple> diagnosis = routine.getDiagnosis();

                    if (diagnosis.isEmpty()) {
                        throw new IllegalStateException("No diagnostic samples collected");
                    }

                    double meanVelocity = diagnosis.stream()
                            .mapToDouble(sample -> Math.abs(sample.velocity()))
                            .average()
                            .orElseThrow();

                    ArrayList<CharacterizationRoutine.voltageVelocityCurrentTriple> steadyStateSamples = new ArrayList<>();

                    for (CharacterizationRoutine.voltageVelocityCurrentTriple sample : diagnosis) {
                        if (Math.abs(sample.velocity()) >= meanVelocity) {
                            steadyStateSamples.add(sample);
                        }
                    }

                    if (steadyStateSamples.isEmpty()) {
                        throw new IllegalStateException("No steady state samples collected, duration likely too short");
                    }

                    double averageVelocity = steadyStateSamples.stream()
                            .mapToDouble(CharacterizationRoutine.voltageVelocityCurrentTriple::velocity)
                            .average()
                            .orElseThrow();

                    double averageVoltage = steadyStateSamples.stream()
                            .mapToDouble(CharacterizationRoutine.voltageVelocityCurrentTriple::voltage)
                            .average()
                            .orElseThrow();

                    double averageCurrent = steadyStateSamples.stream()
                            .mapToDouble(CharacterizationRoutine.voltageVelocityCurrentTriple::current)
                            .average()
                            .orElseThrow();

                    double peakCurrent = diagnosis.stream()
                            .mapToDouble(sample -> Math.abs(sample.current()))
                            .max()
                            .orElseThrow();

                    double averagePercentError = Math.abs(averageVelocity - velocityRPM) / Math.abs(velocityRPM) * 100;

                    boolean moved = diagnosis.stream()
                            .anyMatch(sample -> Math.abs(sample.velocity()) > 1);

                    velocityDiagnosis = new NoGravityVelocitySubsystemDiagnosis(velocityRPM, averageVelocity, averageVoltage,
                            averageCurrent, peakCurrent, averagePercentError, moved);

                    SmartDashboard.putNumber(getName() + "/Diagnostics/Final/Target RPM",
                            velocityDiagnosis.targetRPM());
                    SmartDashboard.putNumber(getName() + "/Diagnostics/Final/Average RPM",
                            velocityDiagnosis.averageSteadyStateVelocity());
                    SmartDashboard.putNumber(getName() + "/Diagnostics/Final/Average Voltage",
                            velocityDiagnosis.averageSteadyStateVoltage());
                    SmartDashboard.putNumber(getName() + "/Diagnostics/Final/Average Current",
                            velocityDiagnosis.averageSteadyStateCurrent());
                    SmartDashboard.putNumber(getName() + "/Diagnostics/Final/Peak Current",
                            velocityDiagnosis.peakCurrent());
                    SmartDashboard.putNumber(getName() + "/Diagnostics/Final/Average Percent Error",
                            velocityDiagnosis.averageSteadyStatePercentError());
                    SmartDashboard.putBoolean(getName() + "/Diagnostics/Final/Moved", velocityDiagnosis.moved());
                }));
    }

    public NoGravityVelocitySubsystemDiagnosis getVelocityDiagnosis() {
        return velocityDiagnosis;
    }

    public ArrayList<CharacterizationRoutine.voltageVelocityCurrentTriple> getDiagnosisSamples() {
        return routine.getDiagnosis();
    }

    public Command gatherDiagnosticData(double velocityRPM, double durationSeconds) {
        return Commands.runOnce(() -> {
            if (velocityRPM == 0) {
                throw new IllegalArgumentException("velocityRPM cannot be 0");
            }
            velocityDiagnosis = null;
        }).andThen(routine.diagnoseVelocitySubsystem(this,
                () -> setTargetRPM(velocityRPM),
                () -> setTargetRPM(0),
                durationSeconds));
    }
}