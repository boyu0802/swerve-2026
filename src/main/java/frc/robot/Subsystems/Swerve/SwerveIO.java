package frc.robot.Subsystems.Swerve;

import java.util.function.Supplier;

import org.littletonrobotics.junction.AutoLog;

import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.Util.SubsystemDataProcessor.IoRefresher;

public interface SwerveIO extends IoRefresher {

    @AutoLog
    class SwerveIOInputs {    
        public Pose2d estimatedRobotPose = new Pose2d();//TODO: can get rid this
        // public Pose2d absoluteSimRobotPose = new Pose2d();//TODO: can get rid this
        public SwerveModuleState[] moduleStates;
        public ChassisSpeeds fieldRelativeChassisSpeeds;
        // public SwerveModuleState[] targetStates;
        public SwerveModulePosition[] modulePositions;
        public Rotation2d gyroAngle =  new Rotation2d();
        public double angularVelocityZ;
        public double timeStamp;//TODO: can get rid this
    }

    @AutoLog
    class ModuleIOInputs{
        public double driveId;//can get rid
        // public double drivePositionRotation;//TODO: can get rid this
        public double driveVelocityRotationsPerSec;
        public double driveAppliedVolts;
        public double driveSuppliedCurrentAmps;

        public double steerId;// can getrid
        public Rotation2d steerAbosolutePositionRad;//TODO: can get rid this
        public double steerPositionRad;
        // public double steerVelocityRadPerSec;//TODO: can get rid this
        public double steerAppliedVolts;
        public double steerSuppliedCurrentAmps;
    }

    void updateSwerveInputs(SwerveIOInputs inputs);

    void updateModuleInputs(ModuleIOInputs... inputs);

    Command applyRequest(Supplier<SwerveRequest> requestSupplier, Subsystem subsystem);

    Command setFieldCentric();

    void periodic();

    void runCharacterization(SwerveRequest request);

    void resetPose(Pose2d newPose);

    void addVisionMeasurement(Pose2d visionRobotPose, double timeStamp);

    void refreshData();

    Command resetGyro();

    SwerveDriveKinematics getSwerveKinematics();

    void setControl(SwerveRequest request);
   
}

