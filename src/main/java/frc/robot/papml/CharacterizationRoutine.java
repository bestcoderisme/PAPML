package frc.robot.papml;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.function.DoubleSupplier;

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
    private ArrayList<FirstMovementSample> movementSamples = new ArrayList<>();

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

    public Command firstMovementRoutine(SmartSubsystem subsystem) {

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
                        // firstMovementCurrentAmps = motor.getCurrent();
                        // firstMovementVoltage = curVoltage;
                        FirstMovementSample peakSample = Collections.max(movementSamples, Comparator.comparingDouble(FirstMovementSample::current));
                        firstMovementCurrentAmps = peakSample.current();
                        firstMovementVoltage = peakSample.voltage();
                        firstMovementDetected = true;

                        SmartDashboard.putNumber(
                                subsystem.name + "/FirstMovement/Current",
                                firstMovementCurrentAmps);

                        SmartDashboard.putBoolean(
                                subsystem.name + "/FirstMovement/Detected", true);
                        SmartDashboard.putNumber(
                                subsystem.name + "/FirstMovement/Voltage",
                                firstMovementVoltage);

                        motor.stop();
                        return;
                    }

                    movementSamples.add(new FirstMovementSample(curVoltage, motor.getVelocity(), motor.getCurrent()));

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

    public Command equilibriumRoutine(SmartSubsystem subsystem, DoubleSupplier getAngleInRadians, boolean inReverse,
            double startVoltage, boolean waitTillStopped) {
        int direction = inReverse ? -1 : 1;
        return Commands.sequence(
                waitTillStopped ? waitTillStopped(subsystem) : Commands.none(),
                Commands.runOnce(() -> {
                    timer.restart();
                    velocityDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
                    accelerationDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
                    curVoltage = startVoltage;
                    motor.setVoltage(curVoltage);
                }),

                Commands.repeatingSequence(
                        Commands.waitUntil(() -> velocitySettled()),
                        Commands.runOnce(() -> {
                            double time = timer.get();

                            samples.addSample(
                                    time,
                                    getAngleInRadians.getAsDouble(),
                                    0,
                                    curVoltage);

                            curVoltage += constraints.equilibriumRampRate * direction;
                            motor.setVoltage(curVoltage);
                        }, subsystem))
                        .until(() -> timer.hasElapsed(constraints.timeLimit)
                                || Math.abs(motor.getVelocity()) >= constraints.maxVelocity
                                || Math.abs(curVoltage) >= constraints.maxVoltage
                                || getAngleInRadians.getAsDouble() >= constraints.rangeConstraints.maxPosition
                                || getAngleInRadians.getAsDouble() <= constraints.rangeConstraints.minPosition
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

    public Command runEquilibriumRoutine(SmartSubsystem subsystem, DoubleSupplier getAngleInRadians) {
        return Commands.sequence(
                equilibriumRoutine(subsystem, getAngleInRadians, false, 0, true),
                equilibriumRoutine(subsystem, getAngleInRadians, true, curVoltage, false))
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


    public record FirstMovementSample(double voltage, double velocity, double current) {}

}