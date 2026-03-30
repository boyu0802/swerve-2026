package frc.robot.Subsystems.Swerve;

import java.util.HashMap;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;

public class SwerveIOCTRE extends SwerveDrivetrain<TalonFX,TalonFX,CANcoder> implements SwerveIO{
    private HashMap<String,BaseStatusSignal> frontLeftSignals = new HashMap<>();
    private HashMap<String,BaseStatusSignal> backLeftSignals = new HashMap<>();
    private HashMap<String,BaseStatusSignal> backRightSignals = new HashMap<>();
    private HashMap<String,BaseStatusSignal> frontRightSignals = new HashMap<>();

    public HashMap<Integer,HashMap<String,BaseStatusSignal>> swerveModuleSignals = new HashMap<>();
    private StatusSignal<AngularVelocity> angularVelocityZ;
    private StatusSignal<Angle> pigeonYaw;

    @SafeVarargs
    public SwerveIOCTRE(SwerveDrivetrainConstants constants, SwerveModuleConstants<?,?,?>... moduleConstants) {
        super(TalonFX::new, TalonFX::new, CANcoder::new, constants, moduleConstants);
        
        this.angularVelocityZ = this.getPigeon2().getAngularVelocityZWorld();
        this.pigeonYaw = this.getPigeon2().getYaw();

        swerveModuleSignals.put(0,frontLeftSignals);
        swerveModuleSignals.put(1,backLeftSignals);
        swerveModuleSignals.put(2,backRightSignals);
        swerveModuleSignals.put(3,frontRightSignals);

        for(int i = 0; i < 4; i++){
            var driveMotor = this.getModule(i).getDriveMotor();
            var angleMotor = this.getModule(i).getSteerMotor();
            var canCoder = this.getModule(i).getEncoder();
            var moduleMap = swerveModuleSignals.get(i);

            moduleMap.put("driveVelocity", driveMotor.getVelocity());
            moduleMap.put("driveCurrent", driveMotor.getSupplyCurrent());
            moduleMap.put("driveVoltage", driveMotor.getMotorVoltage());

            moduleMap.put("anglePosition", angleMotor.getPosition());
            moduleMap.put("angleCurrent", angleMotor.getSupplyCurrent());
            moduleMap.put("angleVoltage", angleMotor.getMotorVoltage());
            moduleMap.put("angleAbsolutePosition", canCoder.getAbsolutePosition());

            driveMotor.setPosition(0.0);
        }

        
        BaseStatusSignal.setUpdateFrequencyForAll(250,pigeonYaw,angularVelocityZ);
         for(int i = 0; i < 4; i++){
            var moduleMap = swerveModuleSignals.get(i);
            
            // Critical Signals for Odometry/Control (100Hz)
            BaseStatusSignal.setUpdateFrequencyForAll(250, 
                moduleMap.get("driveVelocity"),
                moduleMap.get("anglePosition"),
                moduleMap.get("angleAbsolutePosition") // CANcoder
            );

            // Telemetry Signals (20Hz)
            BaseStatusSignal.setUpdateFrequencyForAll(50, 
                moduleMap.get("driveCurrent"),
                moduleMap.get("driveVoltage"),
                moduleMap.get("angleCurrent"),
                moduleMap.get("angleVoltage")
            );
         }

         
    }

    public void updateSwerveInputs(SwerveIOInputs inputs){
        SwerveDriveState driveState = this.getStateCopy().clone();
        inputs.gyroAngle = Rotation2d.fromDegrees(pigeonYaw.getValueAsDouble());
        inputs.moduleStates = driveState.ModuleStates;
        inputs.modulePositions = driveState.ModulePositions;
        inputs.timeStamp = Utils.currentTimeToFPGATime(driveState.Timestamp);
        inputs.estimatedRobotPose = driveState.Pose;
        // inputs.targetStates = driveState.ModuleTargets;
        inputs.angularVelocityZ = this.angularVelocityZ.getValueAsDouble();
        inputs.fieldRelativeChassisSpeeds = ChassisSpeeds.fromRobotRelativeSpeeds(driveState.Speeds, driveState.Pose.getRotation());
    }

    public void updateModuleInputs(ModuleIOInputs... inputs){

        for(int i = 0; i < 4; i++){
            var moduleMap = swerveModuleSignals.get(i);

            inputs[i].driveId = this.getModule(i).getDriveMotor().getDeviceID();
            // inputs[i].drivePositionRotation = moduleMap.get("drivePosition").getValueAsDouble();
            inputs[i].driveVelocityRotationsPerSec = moduleMap.get("driveVelocity").getValueAsDouble();
            inputs[i].driveAppliedVolts = moduleMap.get("driveVoltage").getValueAsDouble();
            inputs[i].driveSuppliedCurrentAmps = moduleMap.get("driveCurrent").getValueAsDouble();

            inputs[i].steerId = this.getModule(i).getSteerMotor().getDeviceID();
            // inputs[i].steerAbosolutePositionRad = Rotation2d.fromRotations(moduleMap.get("angleAbsolutePosition").getValueAsDouble());
            inputs[i].steerPositionRad = Units.rotationsToRadians(moduleMap.get("anglePosition").getValueAsDouble());
            // inputs[i].steerVelocityRadPerSec = Units.rotationsToRadians(moduleMap.get("angleVelocity").getValueAsDouble());
            inputs[i].steerAppliedVolts = moduleMap.get("angleVoltage").getValueAsDouble();
            inputs[i].steerSuppliedCurrentAmps = moduleMap.get("angleCurrent").getValueAsDouble();
        }

    }

    public Command applyRequest(
            Supplier<SwerveRequest> requestSupplier, Subsystem subsystem) {
        return Commands.runOnce(() -> super.setControl(requestSupplier.get()), subsystem);
    }

    public Command setFieldCentric(){
        return Commands.runOnce(()-> super.seedFieldCentric());
    }


    public Command resetGyro(){
        double newYaw = Rotation2d.kZero.getDegrees();
        return Commands.runOnce(()->super.getPigeon2().setYaw(newYaw));
    }
   
    @Override
    public void refreshData(){
        for(int i = 0; i < 4; i++){
            var moduleMap = swerveModuleSignals.get(i);
            BaseStatusSignal[] signals = moduleMap.values().toArray(new BaseStatusSignal[]{});
            
            for (BaseStatusSignal signal : signals){
                BaseStatusSignal.refreshAll(signal);
            };
        }
        
        BaseStatusSignal.refreshAll(angularVelocityZ,pigeonYaw);

    }

    public void resetPose(Pose2d pose){
        super.resetPose(pose);
    }

    public void addVisionMeasurement(Pose2d visionRobotPose, double timeStamp){
        super.addVisionMeasurement(visionRobotPose, timeStamp);
    }

    public void periodic(){
    }

    public void runCharacterization(SwerveRequest request){
        setControl(request);
    }


    public SwerveDriveKinematics getSwerveKinematics(){
        return super.getKinematics();
    }

    public void setControl(SwerveRequest request){
        super.setControl(request);
    }
}