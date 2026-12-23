package frc.robot.papml;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Objects;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.papml.CharacterizationRoutine.voltageVelocityCurrentTriple;
import frc.robot.papml.abstraction.encoder.AbsoluteCTREEncoder;
import frc.robot.papml.abstraction.encoder.AbsoluteEncoder;
import frc.robot.papml.abstraction.motor.CTREMotor;
import frc.robot.papml.abstraction.motor.Motor;

public class DrivetrainSubsystem extends SubsystemBase {
    public record DriveTrainSubsystemDiagnostic(
            double averageVelocity,
            double averageCurrent,
            double peakCurrent,
            double percentDeviationFromMean,
            boolean moved) {
    }

    private final EnumMap<ModuleType, Module> modules;
    private final String name;
    private DriveTrainSubsystemDiagnostic[] velocityDiagnosis;

    public DrivetrainSubsystem(String name) {
        this.name = name;
        this.modules = new EnumMap<>(ModuleType.class);
    }

    private void addModule(Module module) {
        if (modules.containsKey(module.moduleType)) {
            throw new IllegalArgumentException("Module already exists: " + module.moduleType);
        }

        modules.put(module.moduleType, module);
    }

    public DrivetrainSubsystem addFrontLeftModule(NoGravityVelocitySubsystem driveMotor,
            NoGravityVelocitySubsystem steerMotor, AbsoluteEncoder moduleEncoder) {
        addModule(new Module(ModuleType.FRONT_LEFT, driveMotor, steerMotor, moduleEncoder));
        return this;
    }

    public DrivetrainSubsystem addFrontRightModule(NoGravityVelocitySubsystem driveMotor,
            NoGravityVelocitySubsystem steerMotor, AbsoluteEncoder moduleEncoder) {
        addModule(new Module(ModuleType.FRONT_RIGHT, driveMotor, steerMotor, moduleEncoder));
        return this;
    }

    public DrivetrainSubsystem addBackLeftModule(NoGravityVelocitySubsystem driveMotor,
            NoGravityVelocitySubsystem steerMotor, AbsoluteEncoder moduleEncoder) {
        addModule(new Module(ModuleType.BACK_LEFT, driveMotor, steerMotor, moduleEncoder));
        return this;
    }

    public DrivetrainSubsystem addBackRightModule(NoGravityVelocitySubsystem driveMotor,
            NoGravityVelocitySubsystem steerMotor, AbsoluteEncoder moduleEncoder) {
        addModule(new Module(ModuleType.BACK_RIGHT, driveMotor, steerMotor, moduleEncoder));
        return this;
    }

    // steeringMotorClass must be an official PAPML Wrapper class
    // driveMotorClass must be an official PAPML Wrapper class
    public DrivetrainSubsystem usePAPMLStandardizedCTREModuleConfiguration(Class steeringMotorClass,
            Class driveMotorClass) {

        addFrontLeftModule(
                new NoGravityVelocitySubsystem("Front Left Drive", new CTREMotor(new TalonFX(8)), 0, 0,
                        CharacterizationConstraints.createDefaultDrivetrainModule(), 0),
                new NoGravityVelocitySubsystem("Front Left Steer", new CTREMotor(new TalonFX(7)), 0, 0,
                        CharacterizationConstraints.createDefaultDrivetrainModule(), 0),
                new AbsoluteCTREEncoder(new CANcoder(9)));

        addFrontRightModule(
                new NoGravityVelocitySubsystem("Front Right Drive", new CTREMotor(new TalonFX(11)), 0, 0,
                        CharacterizationConstraints.createDefaultDrivetrainModule(), 0),
                new NoGravityVelocitySubsystem("Front Right Steer", new CTREMotor(new TalonFX(10)), 0, 0,
                        CharacterizationConstraints.createDefaultDrivetrainModule(), 0),
                new AbsoluteCTREEncoder(new CANcoder(12)));

        addBackLeftModule(
                new NoGravityVelocitySubsystem("Back Left Drive", new CTREMotor(new TalonFX(2)), 0, 0,
                        CharacterizationConstraints.createDefaultDrivetrainModule(), 0),
                new NoGravityVelocitySubsystem("Back Left Steer", new CTREMotor(new TalonFX(1)), 0, 0,
                        CharacterizationConstraints.createDefaultDrivetrainModule(), 0),
                new AbsoluteCTREEncoder(new CANcoder(3)));

        addBackRightModule(
                new NoGravityVelocitySubsystem("Back Right Drive", new CTREMotor(new TalonFX(5)), 0, 0,
                        CharacterizationConstraints.createDefaultDrivetrainModule(), 0),
                new NoGravityVelocitySubsystem("Back Right Steer", new CTREMotor(new TalonFX(4)), 0, 0,
                        CharacterizationConstraints.createDefaultDrivetrainModule(), 0),
                new AbsoluteCTREEncoder(new CANcoder(6)));

        validateModules();
        return this;
    }

    private void validateModules() {
        List<ModuleType> missingModules = new ArrayList<>();

        for (ModuleType type : ModuleType.values()) {
            if (!modules.containsKey(type)) {
                missingModules.add(type);
            }
        }

        if (!missingModules.isEmpty()) {
            throw new IllegalStateException(
                    "Missing drivetrain modules: " + missingModules);
        }
    }

    private static class Module {
        private final NoGravityVelocitySubsystem driveMotor;
        private final NoGravityVelocitySubsystem steerMotor;
        private final AbsoluteEncoder moduleEncoder;
        private final ModuleType moduleType;

        public Module(ModuleType moduleType, NoGravityVelocitySubsystem driveMotor,
                NoGravityVelocitySubsystem steerMotor, AbsoluteEncoder moduleEncoder) {
            this.moduleType = Objects.requireNonNull(moduleType);
            this.driveMotor = Objects.requireNonNull(driveMotor);
            this.steerMotor = Objects.requireNonNull(steerMotor);
            this.moduleEncoder = Objects.requireNonNull(moduleEncoder);
        }
    }

    private enum ModuleType {
        FRONT_LEFT,
        FRONT_RIGHT,
        BACK_LEFT,
        BACK_RIGHT
    }

    public Command runDriveQuasistaticCalibrationCommand(boolean isForward) {
        Command command = Commands.parallel();
        for (Module module : modules.values()) {
            command = command.alongWith(module.driveMotor.runQuasistaticCalibrationCommand(isForward));
        }
        return command
                .finallyDo(interrupted -> {
                    stopAllMotors();
                });
    }

    public Command runSteerQuasistaticCalibrationCommand(boolean isForward) {
        Command command = Commands.parallel();
        for (Module module : modules.values()) {
            command = command.alongWith(module.steerMotor.runQuasistaticCalibrationCommand(isForward));
        }
        return command
                .finallyDo(interrupted -> {
                    stopAllMotors();
                });

    }

    public Command runDriveDynamicCalibrationCommand(boolean isForward) {
        Command command = Commands.parallel();
        for (Module module : modules.values()) {
            command = command.alongWith(module.driveMotor.runDynamicCalibrationCommand(isForward));
        }
        return command
                .finallyDo(interrupted -> {
                    stopAllMotors();
                });

    }

    public Command runSteerDynamicCalibrationCommand(boolean isForward) {
        Command command = Commands.parallel();
        for (Module module : modules.values()) {
            command = command.alongWith(module.steerMotor.runDynamicCalibrationCommand(isForward));
        }
        return command
                .finallyDo(interrupted -> {
                    stopAllMotors();
                });

    }

    public Command regressAllSamples() {
        Command command = Commands.sequence();
        for (Module module : modules.values()) {
            command = command.andThen(module.driveMotor.regressSamples());
            command = command.andThen(module.steerMotor.regressSamples());
        }
        return command;
    }

    public Command regressDriveSamples() {
        Command command = Commands.sequence();
        for (Module module : modules.values()) {
            command = command.andThen(module.driveMotor.regressSamples());
        }
        return command;
    }

    public Command regressSteerSamples() {
        Command command = Commands.sequence();
        for (Module module : modules.values()) {
            command = command.andThen(module.steerMotor.regressSamples());
        }
        return command;
    }

    public void stopAllMotors() {
        for (Module module : modules.values()) {
            module.driveMotor.stop();
            module.steerMotor.stop();
        }
    }

    public void diagnoseVelocityWhileCalibratingFF(double tolerance) {
        tolerance = Math.abs(tolerance);
        double[] meanVelocities = new double[4];
        double sum = 0;

        for (int i = 0; i < modules.size(); i++) {
            Module module = modules.get(ModuleType.values()[i]);
            meanVelocities[i] = module.driveMotor.getSamples().getAbsoluteMeanVelocity();
            if (Double.isNaN(meanVelocities[i])) {
                DriverStation.reportError("Module " + ModuleType.values()[i] + " has no velocity samples.", false);
                return;
            }
            if (meanVelocities[i] == 0) {
                DriverStation.reportError("Module " + ModuleType.values()[i]
                        + " has zero mean velocity, is stationary or has sensor fault.", false);
                return;
            }
            sum += meanVelocities[i];
        }

        double meanOfMeanVelocities = sum / meanVelocities.length;

        for (int i = 0; i < meanVelocities.length; i++) {
            double error = (meanVelocities[i] - meanOfMeanVelocities) / meanOfMeanVelocities;
            if (meanVelocities[i] < (1 - tolerance) * meanOfMeanVelocities) {
                DriverStation.reportError("Module " + ModuleType.values()[i] + " is underperforming.", false);
            }
            if (meanVelocities[i] > (1 + tolerance) * meanOfMeanVelocities) {
                DriverStation.reportError("Module " + ModuleType.values()[i] + " is overperforming.", false);
            }
            double[] velocityAndErrorPair = { meanVelocities[i], error };
            SmartDashboard.putNumberArray(name + "/Module " + ModuleType.values()[i] + " Mean Velocity and Error",
                    velocityAndErrorPair);
        }
    }

    public void diagnoseVelocityWhileCalibratingFFDefaultTolerance() {
        diagnoseVelocityWhileCalibratingFF(0.1);
    }

    public Command diagnoseVelocityWhileCalibratingFFCommand(double tolerance) {
        return Commands.runOnce(() -> diagnoseVelocityWhileCalibratingFF(tolerance), this);
    }

    public Command diagnoseVelocityWhileCalibratingFFDefaultToleranceCommand() {
        return Commands.runOnce(() -> diagnoseVelocityWhileCalibratingFF(0.1), this);
    }

    public Command runFirstMovementCalibrationCommand() {
        Command command = Commands.parallel();
        for (Module module : modules.values()) {
            command = command.alongWith(module.driveMotor.runFirstMovementCalibrationCommand());
        }
        return command
                .finallyDo(interrupted -> {
                    stopAllMotors();
                });
    }

    public Command runDiagnosisCommand(double targetRPMDrive, double targetRPMSteer, double durationSeconds) {
        Command initialize = Commands.runOnce(() -> {
            if (targetRPMDrive == 0) {
                throw new IllegalArgumentException("targetRPMDrive cannot be 0");
            }
            if (targetRPMSteer == 0) {
                throw new IllegalArgumentException("targetRPMSteer cannot be 0");
            }
            validateModules();
            velocityDiagnosis = null;
        });
        Command command = Commands.parallel();
        for (Module module : modules.values()) {
            command = command.alongWith(module.driveMotor.gatherDiagnosticData(targetRPMDrive, durationSeconds));
            command = command.alongWith(module.steerMotor.gatherDiagnosticData(targetRPMSteer, durationSeconds));
        }

        return initialize.andThen(command).andThen(this::diagnoseVelocity);
    }

    private List<voltageVelocityCurrentTriple> getSteadyStateSamples(NoGravityVelocitySubsystem motor) {
        List<voltageVelocityCurrentTriple> samples = motor.getDiagnosisSamples();

        if (samples.isEmpty()) {
            throw new IllegalStateException(motor.getName() + " has no diagnostic samples.");
        }

        double meanVelocity = samples.stream()
                .mapToDouble(sample -> Math.abs(sample.velocity()))
                .average()
                .orElseThrow();

        List<voltageVelocityCurrentTriple> steadyStateSamples = samples.stream()
                .filter(sample -> Math.abs(sample.velocity()) >= meanVelocity)
                .toList();

        if (steadyStateSamples.isEmpty()) {
            throw new IllegalStateException(motor.getName() + " has no steady-state samples.");
        }

        return steadyStateSamples;
    }

    private DriveTrainSubsystemDiagnostic diagnoseMotor(
            List<voltageVelocityCurrentTriple> steadyStateSamples,
            List<voltageVelocityCurrentTriple> diagnosticSamples,
            double meanVelocity,
            String moduleName,
            String motorType) {

        double averageVelocity = steadyStateSamples.stream()
                .mapToDouble(sample -> sample.velocity())
                .average().orElseThrow();

        double averageCurrent = steadyStateSamples.stream()
                .mapToDouble(sample -> sample.current())
                .average().orElseThrow();

        double peakCurrent = diagnosticSamples.stream()
                .mapToDouble(sample -> Math.abs(sample.current()))
                .max().orElseThrow();

        boolean moved = diagnosticSamples.stream()
                .anyMatch(sample -> Math.abs(sample.velocity()) > 1);

        double percentDeviation = meanVelocity > 0
                ? (Math.abs(averageVelocity) - meanVelocity) / meanVelocity * 100
                : Double.NaN;

        DriveTrainSubsystemDiagnostic diagnosis = new DriveTrainSubsystemDiagnostic(
                averageVelocity,
                averageCurrent,
                peakCurrent,
                percentDeviation,
                moved);

        String key = name + "/Diagnostics/Final/" + moduleName + "/" + motorType + "/";

        SmartDashboard.putNumber(key + "Average RPM", averageVelocity);
        SmartDashboard.putNumber(key + "Average Current", averageCurrent);
        SmartDashboard.putNumber(key + "Peak Current", peakCurrent);
        SmartDashboard.putNumber(key + "Percent Deviation", percentDeviation);
        SmartDashboard.putBoolean(key + "Moved", moved);

        return diagnosis;
    }

    private void diagnoseVelocity() {
        ArrayList<List<voltageVelocityCurrentTriple>> driveSamples = new ArrayList<>();
        ArrayList<List<voltageVelocityCurrentTriple>> steerSamples = new ArrayList<>();

        double meanDriveVelocity = 0;
        double meanSteerVelocity = 0;

        for (Module module : modules.values()) {
            List<voltageVelocityCurrentTriple> drive = getSteadyStateSamples(module.driveMotor);
            List<voltageVelocityCurrentTriple> steer = getSteadyStateSamples(module.steerMotor);

            driveSamples.add(drive);
            steerSamples.add(steer);

            meanDriveVelocity += Math.abs(drive.stream()
                    .mapToDouble(sample -> sample.velocity()).average().orElseThrow());

            meanSteerVelocity += Math.abs(steer.stream()
                    .mapToDouble(sample -> sample.velocity()).average().orElseThrow());
        }

        meanDriveVelocity /= modules.size();
        meanSteerVelocity /= modules.size();

        velocityDiagnosis = new DriveTrainSubsystemDiagnostic[modules.size() * 2];

        int i = 0;
        int moduleIndex = 0;

        for (Module module : modules.values()) {
            velocityDiagnosis[i++] = diagnoseMotor(driveSamples.get(moduleIndex),
                    module.driveMotor.getDiagnosisSamples(), meanDriveVelocity,
                    module.moduleType.name(), "Drive");

            velocityDiagnosis[i++] = diagnoseMotor(
                    steerSamples.get(moduleIndex), module.steerMotor.getDiagnosisSamples(),
                    meanSteerVelocity,
                    module.moduleType.name(), "Steer");
            moduleIndex++;
        }
    }

    public Command setAllVelocities(double targetRPM) {
        Command sequence = Commands.sequence();
        for (Module module : modules.values()) {
            sequence = sequence.andThen(module.driveMotor.setTargetRPMCmd(targetRPM));
        }
        return sequence;
    }

}
