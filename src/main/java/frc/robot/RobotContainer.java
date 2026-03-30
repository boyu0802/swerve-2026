// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Generated.TunerConstants;
import frc.robot.Subsystems.Swerve.SwerveIOCTRE;
import frc.robot.Subsystems.Swerve.SwerveSubsystem;

public class RobotContainer {
    private final CommandXboxController driverController = new CommandXboxController(0);
    private final double kDriveDeadband = 0.03;
  private final double kRotationDeadband = 0.03;
  private final double kDrivetrainRadius = Math.hypot(TunerConstants.kFrontLeftXPos.baseUnitMagnitude(), TunerConstants.kFrontLeftYPos.baseUnitMagnitude());
  private final double kMaxAngularVelocity = TunerConstants.kSpeedAt12Volts.baseUnitMagnitude() / kDrivetrainRadius;
  // private final CommandXboxController testController = new CommandXboxController(2);
    private final SendableChooser<Command> autoChooser;

  private final SwerveRequest.FieldCentric driveRequest = new SwerveRequest.FieldCentric()
    .withVelocityX(0)
    .withVelocityY(0)
    .withRotationalRate(0)
    .withDriveRequestType(DriveRequestType.Velocity)
    .withDeadband(kDriveDeadband * TunerConstants.kSpeedAt12Volts.baseUnitMagnitude())
    .withRotationalDeadband(kRotationDeadband * kMaxAngularVelocity);

      private final SwerveSubsystem swerveSubsystem;


  public RobotContainer() {

    swerveSubsystem = new SwerveSubsystem(new SwerveIOCTRE(TunerConstants.DrivetrainConstants,TunerConstants.FrontLeft,TunerConstants.BackLeft,TunerConstants.BackRight,TunerConstants.FrontRight));




    swerveSubsystem.setDefaultCommand(
      swerveSubsystem.applyRequest(
        () -> driveRequest
          .withVelocityX(-driverController.getLeftY()*TunerConstants.kSpeedAt12Volts.baseUnitMagnitude())
          .withVelocityY(-driverController.getLeftX()*TunerConstants.kSpeedAt12Volts.baseUnitMagnitude())
          .withRotationalRate(-driverController.getRightX()*kMaxAngularVelocity)
      )
    );


    autoChooser = AutoBuilder.buildAutoChooser("Test");
    SmartDashboard.putData("Auto Mode", autoChooser);
    configureBindings();
  }

  private void configureBindings() {
    driverController.y().onTrue(swerveSubsystem.setFieldCentric());
    driverController.x().whileTrue(swerveSubsystem.brake());


  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
