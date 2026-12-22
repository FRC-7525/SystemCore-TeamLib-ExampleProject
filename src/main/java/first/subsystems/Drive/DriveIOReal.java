package first.subsystems.Drive;

import java.util.concurrent.ConcurrentLinkedQueue;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.configs.Slot0Configs;
import static first.GlobalConstants.CAN_TIMEOUT;
import static first.GlobalConstants.MAX_CAN_RETRIES;
import static org.wpilib.units.Units.Seconds;
import org.team7525.io.PhoenixUtil;
import org.wpilib.math.geometry.Rotation2d;
import java.util.ArrayList;
import java.util.List;
import java.util.Queue;
import org.team7525.swerve.Module;
import static first.subsystems.Drive.TunerConstants.*;
import first.subsystems.Drive.TunerConstants.TunerSwerveDrivetrain;

public class DriveIOReal implements DriveIO {
    protected final TunerSwerveDrivetrain drivetrain;

    // 250 Hz Queues
    private record OdometrySample(
        double timestamp,
        double gyroYawRadians,
        double[] drivePositionsMeters,
        double[] steerAnglesRadians
    ) {}

    private final Queue<OdometrySample> odometryQueue = new ConcurrentLinkedQueue<>();
    private final Module frontLeftModule;
    private final Module frontRightModule;
    private final Module backLeftModule;
    private final Module backRightModule;

    private SwerveRequest.RobotCentric robotRelative = new SwerveRequest.RobotCentric();
    private SwerveRequest.FieldCentric fieldRelative = new SwerveRequest.FieldCentric();
    private SwerveRequest.FieldCentricFacingAngle fieldRelativeFacing = new SwerveRequest.FieldCentricFacingAngle();
    // TODO: Tune heading gains on the robot; zero gains disable snake-drive heading correction.
    private double snakeHeadingKP = 0.0;
    private double snakeHeadingKI = 0.0;
    private double snakeHeadingKD = 0.0;
    private final SwerveRequest.SysIdSwerveTranslation sysIdTranslation = new SwerveRequest.SysIdSwerveTranslation();

    public DriveIOReal() {
        drivetrain = new TunerSwerveDrivetrain(DrivetrainConstants, FrontLeft, FrontRight, BackLeft, BackRight);
        frontLeftModule = new Module(drivetrain.getModule(0).getDriveMotor(), drivetrain.getModule(0).getSteerMotor(), drivetrain.getModule(0).getEncoder());
        frontRightModule = new Module(drivetrain.getModule(1).getDriveMotor(), drivetrain.getModule(1).getSteerMotor(), drivetrain.getModule(1).getEncoder());
        backLeftModule = new Module(drivetrain.getModule(2).getDriveMotor(), drivetrain.getModule(2).getSteerMotor(), drivetrain.getModule(2).getEncoder());
        backRightModule = new Module(drivetrain.getModule(3).getDriveMotor(), drivetrain.getModule(3).getSteerMotor(), drivetrain.getModule(3).getEncoder());

        drivetrain.registerTelemetry(state -> {

            int count = state.ModulePositions.length;

            double[] distances = new double[count];
            double[] angles = new double[count];

            for (int i = 0; i < count; i++) {
                distances[i] = state.ModulePositions[i].distance;
                angles[i] = state.ModulePositions[i].angle.getRadians();
            }

            odometryQueue.add(new OdometrySample(
                state.Timestamp,
                state.RawHeading.getRadians(),
                distances,
                angles
            ));
        });
    }

    @Override
    @SuppressWarnings("WPILib.CoroutineYieldInLoop")
    public void updateInputs(DriveIOInputsAutoLogged inputs) {
        List<OdometrySample> samples = new ArrayList<>();

        OdometrySample sample;
        while ((sample = odometryQueue.poll()) != null) {
            samples.add(sample);
        }

        inputs.odometryTimestamps = new double[samples.size()];
        inputs.gyroYaws = new Rotation2d[samples.size()];
        inputs.modulePositions = new SwerveModulePosition[samples.size()][];

        for (int i = 0; i < samples.size(); i++) {
            sample = samples.get(i);
            inputs.odometryTimestamps[i] = sample.timestamp;
            inputs.gyroYaws[i] = Rotation2d.fromRadians(sample.gyroYawRadians);
            inputs.modulePositions[i] = new SwerveModulePosition[sample.drivePositionsMeters.length];
            for (int j = 0; j < sample.drivePositionsMeters.length; j++) {
                inputs.modulePositions[i][j] = new SwerveModulePosition(sample.drivePositionsMeters[j], Rotation2d.fromRadians(sample.steerAnglesRadians[j]));
            }
        }


        var state = drivetrain.getStateCopy();
        inputs.gyroYawDeg = state.RawHeading.getDegrees();
        inputs.gyroConnected = drivetrain.getPigeon2().isConnected(); // TODO
        inputs.FLModule = frontLeftModule.getModuleData();
        inputs.FRModule = frontRightModule.getModuleData();
        inputs.BLModule = backLeftModule.getModuleData();
        inputs.BRModule = backRightModule.getModuleData();
        inputs.velocities = state.Velocity;
        inputs.setpoints = state.ModuleTargets;
        inputs.measuredStates = state.ModuleVelocities;
        inputs.odometryFrequency = drivetrain.getOdometryFrequency();
		inputs.timestamp = state.Timestamp;
		inputs.failedDataAquisitions = state.FailedDaqs;
		inputs.robotYawDeg = state.Pose.getRotation().getDegrees();
		inputs.fullRobotRotation = drivetrain.getRotation3d();
    }

    @Override
    public void driveRobotRelative(ChassisVelocities velocities) {
        drivetrain.setControl(robotRelative.withVelocityX(velocities.vx).withVelocityY(velocities.vy).withRotationalRate(velocities.omega));
    }

    @Override
    public void driveFieldRelative(ChassisVelocities velocities) {
        drivetrain.setControl(fieldRelative.withVelocityX(velocities.vx).withVelocityY(velocities.vy).withRotationalRate(velocities.omega));
    }

    @Override
    public void driveFieldRelativeFacing(ChassisVelocities velocities, Rotation2d facing) {
        drivetrain.setControl(fieldRelativeFacing.withVelocityX(velocities.vx).withVelocityY(velocities.vy).withHeadingPID(snakeHeadingKP, snakeHeadingKI, snakeHeadingKD).withTargetDirection(facing));
    }    

    @Override
    public void driveSysId(double voltage) {
        drivetrain.setControl(sysIdTranslation.withVolts(voltage));
    }

    @Override
    public void setDriveGains(double kP, double kI, double kD, double kS, double kV, double kA) {
        applyDriveGains(drivetrain.getModule(0).getDriveMotor(), kP, kI, kD, kS, kV, kA);
        applyDriveGains(drivetrain.getModule(1).getDriveMotor(), kP, kI, kD, kS, kV, kA);
        applyDriveGains(drivetrain.getModule(2).getDriveMotor(), kP, kI, kD, kS, kV, kA);
        applyDriveGains(drivetrain.getModule(3).getDriveMotor(), kP, kI, kD, kS, kV, kA);
    }

    @Override
    public void setSteerGains(double kP, double kI, double kD, double kS, double kV, double kA) {
        applySteerGains(drivetrain.getModule(0).getSteerMotor(), kP, kI, kD, kS, kV, kA);
        applySteerGains(drivetrain.getModule(1).getSteerMotor(), kP, kI, kD, kS, kV, kA);
        applySteerGains(drivetrain.getModule(2).getSteerMotor(), kP, kI, kD, kS, kV, kA);
        applySteerGains(drivetrain.getModule(3).getSteerMotor(), kP, kI, kD, kS, kV, kA);
    }

    private void applyDriveGains(com.ctre.phoenix6.hardware.TalonFX motor, double kP, double kI, double kD, double kS, double kV, double kA) {
        PhoenixUtil.tryUntilOk(MAX_CAN_RETRIES, () -> motor.getConfigurator().apply(new Slot0Configs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKV(kV).withKA(kA), CAN_TIMEOUT.in(Seconds)));
    }

    private void applySteerGains(com.ctre.phoenix6.hardware.TalonFX motor, double kP, double kI, double kD, double kS, double kV, double kA) {
        PhoenixUtil.tryUntilOk(MAX_CAN_RETRIES, () -> motor.getConfigurator().apply(new Slot0Configs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKV(kV).withKA(kA), CAN_TIMEOUT.in(Seconds)));
    }

    @Override
    public void setSnakeHeadingGains(double kP, double kI, double kD) {
        snakeHeadingKP = kP;
        snakeHeadingKI = kI;
        snakeHeadingKD = kD;
    }
}
