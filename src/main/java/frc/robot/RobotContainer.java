// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.papml.CharacterizationConstraints;
import frc.robot.papml.DrivetrainSubsystem;
import frc.robot.papml.NoGravityVelocitySubsystem;
import frc.robot.papml.VariableGravityPositionSubsystem;
import frc.robot.papml.CharacterizationConstraints.PIDGetToSettledPositionMode;
import frc.robot.papml.abstraction.motor.CTREMotor;
import frc.robot.papml.abstraction.motor.REVMotor;

import java.util.Optional;

import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  // DrivetrainSubsystem drivetrain= new DrivetrainSubsystem("Drivetrain").usePAPMLStandardizedCTREModuleConfiguration(getClass(), getClass());
  // Replace with CommandPS4Controller or CommandJoystick if needed
  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  // private NoGravityVelocitySubsystem flyWheel;
  public VariableGravityPositionSubsystem arm;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
      // REVMotor flyWheelMotorLeader = new REVMotor(new SparkFlex(18, MotorType.kBrushless));
      // REVMotor flyWheelMotorFollower = new REVMotor(new SparkFlex(19, MotorType.kBrushless));
      CTREMotor armMotorCTRE = new CTREMotor(new TalonFX(1));
      armMotorCTRE.setInverted(true);
      
      arm = new VariableGravityPositionSubsystem("arm", armMotorCTRE, Math.toRadians(5), 3, CharacterizationConstraints.createDefaultArm(Math.toRadians(195), Math.toRadians(270), Math.toRadians(303))
      .withPidGetToSettledPositionMode(PIDGetToSettledPositionMode.RUN_INTO_HARD_STOP)
      .withHardStopConstraints(0.45, 0.05, true),
      1, Math.toRadians(180));
      // flyWheelMotorFollower.follow(flyWheelMotorLeader, true);
      // flyWheel = new NoGravityVelocitySubsystem("flyWheel", flyWheelMotorLeader, 0.005, 5, CharacterizationConstraints.createDefaultFlywheel(), 3000);
    // Configure the trigger bindings
    configureBindings();
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    // Schedule `ExampleCommand` when `exampleCondition` changes to `true`

    // Schedule `exampleMethodCommand` when the Xbox controller's B button is pressed,
    // cancelling on release.
    // m_driverController.b().whileTrue(m_exampleSubsystem.exampleMethodCommand());
    // m_driverController.a().onTrue(flyWheel.calculateFFGains());
    // m_driverController.y().onTrue(flyWheel.regressSamples());
    // m_driverController.x().onTrue(Commands.runOnce(() -> flyWheel.setTargetRPM(1000)));
    // m_driverController.b().onTrue(flyWheel.calculatePIDGains());
    // m_driverController.back().and(m_driverController.y()).whileTrue(drivetrain.runDriveDynamicCalibrationCommand(true));
    // m_driverController.back().and(m_driverController.x()).whileTrue(drivetrain.runDriveDynamicCalibrationCommand(false));
    // m_driverController.start().and(m_driverController.y()).whileTrue(drivetrain.runDriveQuasistaticCalibrationCommand(true));
    // m_driverController.start().and(m_driverController.x()).whileTrue(drivetrain.runDriveQuasistaticCalibrationCommand(false));
    // m_driverController.a().onTrue(drivetrain.regressDriveSamples());
    // m_driverController.b().onTrue(drivetrain.setAllVelocities(3000))
    // m_driverController.a().onTrue(Commands.runOnce(()->talonFX.set(0.05)));
    m_driverController.a().onTrue(arm.runIntoHardStopCalibrationDegrees(0.6, 0.05, 303, true));
    m_driverController.b().onTrue(arm.tuneFFWithEquilibriumTest(Optional.empty(), true));
    m_driverController.x().onTrue(arm.regressSamples(true));
    m_driverController.y().onTrue(arm.setTargetPositionCmd(Math.toRadians(180)));
    m_driverController.povUp().onTrue(arm.setTargetPositionCmd(Math.toRadians(270)));
    m_driverController.povDown().onTrue(arm.calculatePIDGains());
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return Commands.none();
  }
}
