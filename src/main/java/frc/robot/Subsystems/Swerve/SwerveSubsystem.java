package frc.robot.Subsystems.Swerve;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import java.io.IOException;
import java.util.function.Supplier;

import org.json.simple.parser.ParseException;
import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.SysIdSwerveRotation;
import com.ctre.phoenix6.swerve.SwerveRequest.SysIdSwerveSteerGains;
import com.ctre.phoenix6.swerve.SwerveRequest.SysIdSwerveTranslation;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FileVersionException;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import frc.robot.Util.SubsystemDataProcessor;

public class SwerveSubsystem extends SubsystemBase{
    private SwerveIO io;
    private Object lock = new Object();

    SwerveIOInputsAutoLogged inputs = new SwerveIOInputsAutoLogged();
    ModuleIOInputsAutoLogged FLinputs = new ModuleIOInputsAutoLogged();
    ModuleIOInputsAutoLogged BLinputs = new ModuleIOInputsAutoLogged();
    ModuleIOInputsAutoLogged BRinputs = new ModuleIOInputsAutoLogged();
    ModuleIOInputsAutoLogged FRinputs = new ModuleIOInputsAutoLogged();

    private final PIDConstants TRANSLATION_PID = new PIDConstants(6.75, 0.0, 0.0001);
    private final PIDConstants ROTATION_PID = new PIDConstants(1.95, 0.0, 0.0);

    private final SwerveRequest.SysIdSwerveSteerGains kSteerSysid = new SysIdSwerveSteerGains();
    private final SwerveRequest.SysIdSwerveTranslation kDriveSysid = new SysIdSwerveTranslation();
    private final SwerveRequest.SysIdSwerveRotation kRotationSysid = new SysIdSwerveRotation();
    private final SwerveRequest.ApplyRobotSpeeds swerveAutoRequest = new SwerveRequest.ApplyRobotSpeeds();
    private final SwerveRequest.SwerveDriveBrake brakeRequest = new SwerveRequest.SwerveDriveBrake();


    private final SysIdRoutine m_sysIdRoutineTranslation = new SysIdRoutine(
    new SysIdRoutine.Config(
        null,        // Use default ramp rate (1 V/s)
        Volts.of(4), // Reduce dynamic step voltage to 4 V to prevent brownout
        Seconds.of(5.0),        // Use default timeout (10 s)
        // Log state with SignalLogger class
        (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
    new SysIdRoutine.Mechanism(
        output -> io.runCharacterization(kDriveSysid.withVolts(output)),
        null,
        this
    ));

    /* SysId routine for characterizing steer. This is used to find PID gains for the steer motors. */
    private final SysIdRoutine m_sysIdRoutineSteer = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,        // Use default ramp rate (1 V/s)
            Volts.of(7), // Use dynamic voltage of 7 V
            null,        // Use default timeout (10 s)
            // Log state with SignalLogger class
            (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
        new SysIdRoutine.Mechanism(
            volts -> io.runCharacterization(kSteerSysid.withVolts(volts)),
            null,
            this
        )
    );


    private final SysIdRoutine m_sysIdRoutineRotate = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.of(Math.PI / 6).per(Second),
            /* This is in radians per second, but SysId only supports "volts" */
            Volts.of(Math.PI), // Use dynamic voltage of 7 V
            Seconds.of(7),        // Use default timeout (10 s)
            // Log state with SignalLogger class
            (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
        new SysIdRoutine.Mechanism(
            volts -> {io.runCharacterization(kRotationSysid.withRotationalRate(volts.in(Volts)));
                Logger.recordOutput("DriveSysid/Rotation_Rate", volts.in(Volts));
            
            },
            null,
            this
        )
    );


    private SysIdRoutine m_sysIdRoutineToApply = m_sysIdRoutineSteer;



    public SwerveSubsystem(SwerveIO io){
        this.io = io;
        SubsystemDataProcessor.createSubsystemDataProcessor(io,
            () ->{
                synchronized(lock){
                    io.updateModuleInputs(FLinputs,BLinputs,BRinputs,FRinputs);
                }
        });

        configAutoBuilder();

        // SmartDashboard.putData("Swerve Drive", new Sendable() {
        //     @Override
        //     public void initSendable(SendableBuilder builder) {
        //     builder.setSmartDashboardType("SwerveDrive");

        //     builder.addDoubleProperty("Front Left Angle", () -> FLinputs.steerPositionRad, null);
        //     builder.addDoubleProperty("Front Left Velocity", () -> FLinputs.driveVelocityRotationsPerSec*TunerConstants.kWheelRadius.in(Meters)*2*Math.PI, null);

        //     builder.addDoubleProperty("Front Right Angle", () -> FRinputs.steerPositionRad, null);
        //     builder.addDoubleProperty("Front Right Velocity", () -> FRinputs.driveVelocityRotationsPerSec*TunerConstants.kWheelRadius.in(Meters)*2*Math.PI, null);

        //     builder.addDoubleProperty("Back Left Angle", () -> BLinputs.steerPositionRad, null);
        //     builder.addDoubleProperty("Back Left Velocity", () -> BLinputs.driveVelocityRotationsPerSec*TunerConstants.kWheelRadius.in(Meters)*2*Math.PI, null);

        //     builder.addDoubleProperty("Back Right Angle", () -> BRinputs.steerPositionRad, null);
        //     builder.addDoubleProperty("Back Right Velocity", () -> BRinputs.driveVelocityRotationsPerSec*TunerConstants.kWheelRadius.in(Meters)*2*Math.PI, null);

        //     builder.addDoubleProperty("Robot Angle", () -> inputs.gyroAngle.getRadians(), null);
        //     }
        // });
    }

    private void configAutoBuilder(){
        try {
            var config = RobotConfig.fromGUISettings();
            AutoBuilder.configure(
                this::getRobotPose,
                io::resetPose,
                this::getLastRobotRelativeChassisSpeeds,
                // Consumer of ChassisSpeeds and feedforwards to drive the robot
                (speeds, feedforwards) -> io.setControl(
                    swerveAutoRequest.withSpeeds(speeds)
                        .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
                        .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons())
                        
                ),
                new PPHolonomicDriveController(
                    // PID constants for translation
                    TRANSLATION_PID,
                    // PID constants for rotation
                    ROTATION_PID
                ),
                config,
                // Assume the path needs to be flipped for Red vs Blue, this is normally the case
                () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
                this // Subsystem for requirements
            );

        } catch (Exception ex) {
            DriverStation.reportError("Failed to load PathPlanner config and configure AutoBuilder", ex.getStackTrace());
        }
    }

    public Command applyRequest(Supplier<SwerveRequest> requestSupplier) {
        return io.applyRequest(requestSupplier,this);
    }

    public Command setFieldCentric(){
        return io.setFieldCentric();
    }

 
    public Command resetGyro(){
        return io.resetGyro();
    }

    public Pose2d getRobotPose(){
        return inputs.estimatedRobotPose;
    }

    public ChassisSpeeds getLastRobotRelativeChassisSpeeds(){
        return ChassisSpeeds.fromFieldRelativeSpeeds(inputs.fieldRelativeChassisSpeeds, inputs.gyroAngle);
    }

    @Override
    public void periodic(){
        io.updateSwerveInputs(inputs);
        Logger.processInputs("Subsystems/SwerveDrivetrain", inputs);
        Logger.processInputs("Subsystems/Swerve/Modules/FL", FLinputs);
        Logger.processInputs("Subsystems/Swerve/Modules/BL", BLinputs);
        Logger.processInputs("Subsystems/Swerve/Modules/BR", BRinputs);
        Logger.processInputs("Subsystems/Swerve/Modules/FR", FRinputs);
        
        // io.periodic();


    }

    

    
    public Command brake(){

        return run(() -> io.setControl(brakeRequest));
    }

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return m_sysIdRoutineToApply.quasistatic(direction);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return m_sysIdRoutineToApply.dynamic(direction);
    }

    public SwerveDriveKinematics getKinematics(){
        return io.getSwerveKinematics();
    }

    // public Command autoCrossTrench(){
    //     PathPlannerPath path = null;
    //     try {
    //         switch(FieldConstants.getClosestTrenchEntry(RobotState.getInstance().getRobotPose())){
    //             case LEFT_ALLIANCE_SIDE:
    //                 path = PathPlannerPath.fromChoreoTrajectory("LeftCrossTrench");
    //                 break;
    //             case LEFT_NEUTRAL_SIDE:
    //                 path = PathPlannerPath.fromChoreoTrajectory("LeftBackTrench");
    //                 break;
    //             case RIGHT_NEUTRAL_SIDE:
    //                 path = PathPlannerPath.fromChoreoTrajectory("RightBackTrench");
    //                 break;
    //             case RIGHT_ALLIANCE_SIDE:
    //                 path = PathPlannerPath.fromChoreoTrajectory("RightCrossTrench");
    //                 break;

    //         }
    //     } catch (FileVersionException | IOException | ParseException e) {
    //         e.printStackTrace();
    //     }

    //     PathConstraints constraints = new PathConstraints(
    //     3.0, 2.0,
    //     Units.degreesToRadians(540), Units.degreesToRadians(720));


    //     Command pathfindingCommand = AutoBuilder.pathfindThenFollowPath(path,constraints);

    //     return pathfindingCommand;
    // }

    


}

