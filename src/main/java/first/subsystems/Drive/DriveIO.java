package first.subsystems.Drive;

import org.littletonrobotics.junction.AutoLog;
import org.team7525.swerve.ModuleInputRecords.ModuleData;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

public interface DriveIO {
    @AutoLog
    public static class DriveIOInputs {
        public ModuleData FLModule = new ModuleData();
        public ModuleData FRModule = new ModuleData();
        public ModuleData BLModule = new ModuleData();
        public ModuleData BRModule = new ModuleData();

        ChassisVelocities velocities = new ChassisVelocities();
        SwerveModuleVelocity[] setpoints = new SwerveModuleVelocity[4];
        SwerveModuleVelocity[] measuredStates = new SwerveModuleVelocity[4];
        Rotation3d fullRobotRotation = new Rotation3d();
        public boolean gyroConnected = false;
        public double odometryFrequency = 0.0;
        public double timestamp = 0.0;
        public double gyroYawDeg = 0.0;
        public double robotYawDeg = 0.0;
        public double failedDataAquisitions = 0.0;

        public double[] odometryTimestamps = new double[] {};
        public Rotation2d[] gyroYaws = new Rotation2d[] {};
        public SwerveModulePosition[][] modulePositions = new SwerveModulePosition[][] {};
    }

    public default void updateInputs(DriveIOInputsAutoLogged inputs) {}

    public default void driveRobotRelative(ChassisVelocities velocities) {}

    public default void driveFieldRelative(ChassisVelocities velocities) {}

    public default void driveFieldRelativeFacing(ChassisVelocities velocities, Rotation2d facing) {}
    public default void driveSysId(double voltage) {}
    public default void setDriveGains(double kP, double kI, double kD, double kS, double kV, double kA) {}
    public default void setSteerGains(double kP, double kI, double kD, double kS, double kV, double kA) {}
    public default void setSnakeHeadingGains(double kP, double kI, double kD) {}

}
