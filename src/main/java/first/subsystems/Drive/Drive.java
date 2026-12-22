package first.subsystems.Drive;

import static first.subsystems.Drive.TunerConstants.kSpeedAt12Volts;
import static first.subsystems.Drive.DriveConstants.SUBSYSTEM_NAME;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team7525.subsystem.RogueSubsystem;
import org.team7525.subsystem.annotations.StateAction;
import org.team7525.controlConstants.LoggedTunableNumber;
import org.wpilib.driverstation.XboxController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Timer;
import com.ctre.phoenix6.SignalLogger;
import first.GlobalConstants.Tuning;

import first.GlobalConstants.RobotMode;
import first.subsystems.Drive.DriveConstants.OdometryConstants;
import first.subsystems.Drive.DriveConstants.PhysicalConstants;
import static first.GlobalConstants.ROBOT_MODE;

public class Drive extends RogueSubsystem<DriveStates> {
    private static Drive instance;
    private final DriveIO io;
    private final DriveIOInputsAutoLogged inputs;
    private boolean odometryInitialized = false;
    private final SwerveDrivePoseEstimator swerveDrivePoseEstimator;
    private final XboxController controller = new XboxController(0);
    private final LoggedTunableNumber driveKP = new LoggedTunableNumber("Drive/Tuning/Drive/kP", true, TunerConstants.DRIVE_KP);
    private final LoggedTunableNumber driveKI = new LoggedTunableNumber("Drive/Tuning/Drive/kI", true, TunerConstants.DRIVE_KI);
    private final LoggedTunableNumber driveKD = new LoggedTunableNumber("Drive/Tuning/Drive/kD", true, TunerConstants.DRIVE_KD);
    private final LoggedTunableNumber driveKS = new LoggedTunableNumber("Drive/Tuning/Drive/kS", true, TunerConstants.DRIVE_KS);
    private final LoggedTunableNumber driveKV = new LoggedTunableNumber("Drive/Tuning/Drive/kV", true, TunerConstants.DRIVE_KV);
    private final LoggedTunableNumber driveKA = new LoggedTunableNumber("Drive/Tuning/Drive/kA", true, TunerConstants.DRIVE_KA);
    private final LoggedTunableNumber steerKP = new LoggedTunableNumber("Drive/Tuning/Steer/kP", true, TunerConstants.STEER_KP);
    private final LoggedTunableNumber steerKI = new LoggedTunableNumber("Drive/Tuning/Steer/kI", true, TunerConstants.STEER_KI);
    private final LoggedTunableNumber steerKD = new LoggedTunableNumber("Drive/Tuning/Steer/kD", true, TunerConstants.STEER_KD);
    private final LoggedTunableNumber steerKS = new LoggedTunableNumber("Drive/Tuning/Steer/kS", true, TunerConstants.STEER_KS);
    private final LoggedTunableNumber steerKV = new LoggedTunableNumber("Drive/Tuning/Steer/kV", true, TunerConstants.STEER_KV);
    private final LoggedTunableNumber steerKA = new LoggedTunableNumber("Drive/Tuning/Steer/kA", true, TunerConstants.STEER_KA);
    private final LoggedTunableNumber snakeKP = new LoggedTunableNumber("Drive/Tuning/Snake/kP", true, 0.0);
    private final LoggedTunableNumber snakeKI = new LoggedTunableNumber("Drive/Tuning/Snake/kI", true, 0.0);
    private final LoggedTunableNumber snakeKD = new LoggedTunableNumber("Drive/Tuning/Snake/kD", true, 0.0);
    private final Timer sysIdTimer = new Timer();
    private boolean sysIdRunning;
    private boolean activeSysIdDynamic;
    private boolean activeSysIdForward;
    private boolean sysIdTimedOut;
    
    private Drive(DriveIO io) {
        super("Drive", DriveStates.MANUAL_OPEN_LOOP_FIELD);
        this.io = io;
        inputs = new DriveIOInputsAutoLogged();
        swerveDrivePoseEstimator = new SwerveDrivePoseEstimator(OdometryConstants.KINEMATICS, Rotation2d.ZERO, OdometryConstants.ZERO_MODULE_POSITIONS, new Pose2d());
    }
    
    public static Drive getInstance() {
        if (instance == null) {
            instance = switch (ROBOT_MODE) {
                case RobotMode.REAL -> new Drive(new DriveIOReal());
                case RobotMode.SIM -> new Drive(new DriveIOSim());
                case RobotMode.REPLAY -> new Drive(new DriveIO() {});
                default -> throw new IllegalStateException("Unexpected value: " + ROBOT_MODE);
            };
        }
        return instance;
    }

    @Override
    public void periodic() {
        super.periodic();
        io.updateInputs(inputs);
        Logger.processInputs("DRIVE_INPUTS", inputs);
        updateOdometry();
        if (Tuning.DRIVE) {
            if (driveKP.hasChanged(0) || driveKI.hasChanged(0) || driveKD.hasChanged(0) || driveKS.hasChanged(0) || driveKV.hasChanged(0) || driveKA.hasChanged(0)) {
                io.setDriveGains(driveKP.get(), driveKI.get(), driveKD.get(), driveKS.get(), driveKV.get(), driveKA.get());
            }
            if (steerKP.hasChanged(0) || steerKI.hasChanged(0) || steerKD.hasChanged(0) || steerKS.hasChanged(0) || steerKV.hasChanged(0) || steerKA.hasChanged(0)) {
                io.setSteerGains(steerKP.get(), steerKI.get(), steerKD.get(), steerKS.get(), steerKV.get(), steerKA.get());
            }
            if (snakeKP.hasChanged(0) || snakeKI.hasChanged(0) || snakeKD.hasChanged(0)) {
                io.setSnakeHeadingGains(snakeKP.get(), snakeKI.get(), snakeKD.get());
            }
        }
    }

    private void updateOdometry() {

        for (int sample = 0;
                sample < inputs.odometryTimestamps.length;
                sample++) {

            Rotation2d gyro = inputs.gyroYaws[sample];

            SwerveModulePosition[] positions =
                inputs.modulePositions[sample];

            double timestamp = inputs.odometryTimestamps[sample];

            if (!odometryInitialized) {

                swerveDrivePoseEstimator.resetPosition(
                    gyro,
                    positions,
                    new Pose2d()
                );

                odometryInitialized = true;
                continue;
            }

            swerveDrivePoseEstimator.updateWithTime(
                timestamp,
                gyro,
                positions
            );
        }
    }

    @StateAction("MANUAL_OPEN_LOOP_ROBOT")
    private void runRobotRelativeOpenLoopManual() {
        stopSysId();
        ChassisVelocities requested = new ChassisVelocities(
                Math.pow(controller.getLeftY(), 3) * kSpeedAt12Volts.in(MetersPerSecond), 
                Math.pow(controller.getLeftX(), 3) * kSpeedAt12Volts.in(MetersPerSecond), 
                Math.pow(controller.getRightX(), 3) * kSpeedAt12Volts.in(MetersPerSecond) / PhysicalConstants.DRIVEBASE_RADIUS.in(Meters)
            );
        logRequestedSpeeds(requested);
        io.driveRobotRelative(requested);
    }

    @StateAction("MANUAL_OPEN_LOOP_FIELD")
    private void runFieldRelativeOpenLoopManual() {
        stopSysId();
        ChassisVelocities requested = new ChassisVelocities(
                Math.pow(controller.getLeftY(), 3) * kSpeedAt12Volts.in(MetersPerSecond), 
                Math.pow(controller.getLeftX(), 3) * kSpeedAt12Volts.in(MetersPerSecond), 
                Math.pow(controller.getRightX(), 3) * kSpeedAt12Volts.in(MetersPerSecond) / PhysicalConstants.DRIVEBASE_RADIUS.in(Meters)
            );
        logRequestedSpeeds(requested);
        io.driveFieldRelative(requested);
    }

    @StateAction("SNAKE_DRIVE_MANUAL")
    private void runSnakeDriveManual() {
        stopSysId();
        ChassisVelocities requested = new ChassisVelocities(
                Math.pow(controller.getLeftY(), 3) * kSpeedAt12Volts.in(MetersPerSecond), 
                Math.pow(controller.getLeftX(), 3) * kSpeedAt12Volts.in(MetersPerSecond), 
                0.0
            );
        Rotation2d requestedHeading = Rotation2d.fromRadians(Math.atan2(controller.getRightY(), controller.getRightX()));
        logRequestedSpeeds(requested);
        Logger.recordOutput(SUBSYSTEM_NAME + "/Outputs/RequestedHeadingRadians", requestedHeading.getRadians());
        io.driveFieldRelativeFacing(requested, requestedHeading);
    }

    @StateAction("PRECISION_MANUAL_OPEN_LOOP_FIELD")
    private void runPrecisionManual() {
        stopSysId();
        ChassisVelocities requested = new ChassisVelocities(
                Math.pow(controller.getLeftY(), 3) * kSpeedAt12Volts.in(MetersPerSecond) / 2.0, 
                Math.pow(controller.getLeftX(), 3) * kSpeedAt12Volts.in(MetersPerSecond) / 2.0, 
                Math.pow(controller.getRightX(), 3) * kSpeedAt12Volts.in(MetersPerSecond) / PhysicalConstants.DRIVEBASE_RADIUS.in(Meters) / 3.0
            );
        logRequestedSpeeds(requested);
        io.driveFieldRelative(requested);
    }

    @StateAction("DISABLED")
    private void stop() {
        stopSysId();
        Logger.recordOutput(SUBSYSTEM_NAME + "/Outputs/RequestedSpeeds", new double[] {0.0, 0.0, 0.0});
        io.driveRobotRelative(new ChassisVelocities());
    }

    private void logRequestedSpeeds(ChassisVelocities speeds) {
        Logger.recordOutput(SUBSYSTEM_NAME + "/Outputs/State", getState().getStateString());
        Logger.recordOutput(SUBSYSTEM_NAME + "/Outputs/RequestedSpeeds", new double[] {speeds.vx, speeds.vy, speeds.omega});
    }

    @StateAction({
        "SYSID_QUASISTATIC_FORWARD",
        "SYSID_QUASISTATIC_REVERSE",
        "SYSID_DYNAMIC_FORWARD",
        "SYSID_DYNAMIC_REVERSE"
    })
    private void runSysIdState() {
        boolean dynamic = getState() == DriveStates.SYSID_DYNAMIC_FORWARD
            || getState() == DriveStates.SYSID_DYNAMIC_REVERSE;
        boolean forward = getState() == DriveStates.SYSID_QUASISTATIC_FORWARD
            || getState() == DriveStates.SYSID_DYNAMIC_FORWARD;

        if (sysIdTimedOut && activeSysIdDynamic == dynamic && activeSysIdForward == forward) return;
        if (!sysIdRunning || activeSysIdDynamic != dynamic || activeSysIdForward != forward) {
            activeSysIdDynamic = dynamic;
            activeSysIdForward = forward;
            sysIdRunning = true;
            sysIdTimedOut = false;
            sysIdTimer.restart();
            SignalLogger.writeString("state", (dynamic ? "dynamic" : "quasistatic") + (forward ? "-forward" : "-reverse"));
        }
        if (sysIdTimer.hasElapsed(DriveConstants.SysIdConstants.TIMEOUT_SECONDS)) {
            sysIdTimedOut = true;
            stopSysId();
            Logger.recordOutput(SUBSYSTEM_NAME + "/Outputs/SysIdRequestedVoltageVolts", 0.0);
            return;
        }
        double magnitude = dynamic
            ? DriveConstants.SysIdConstants.STEP_VOLTS
            : Math.min(DriveConstants.SysIdConstants.STEP_VOLTS, sysIdTimer.get() * DriveConstants.SysIdConstants.RAMP_RATE_VOLTS_PER_SECOND);
        double volts = (forward ? 1.0 : -1.0) * magnitude;
        Logger.recordOutput(SUBSYSTEM_NAME + "/Outputs/Mode", "SysIdTranslation");
        Logger.recordOutput(SUBSYSTEM_NAME + "/Outputs/SysIdRequestedVoltageVolts", volts);
        Logger.recordOutput(SUBSYSTEM_NAME + "/SysId/DriveVelocities", inputs.velocities);
        Logger.recordOutput(SUBSYSTEM_NAME + "/SysId/AppliedModuleStates", inputs.measuredStates);
        io.driveSysId(volts);
    }

    private void stopSysId() {
        if (sysIdRunning) {
            io.driveSysId(0.0);
            sysIdRunning = false;
            sysIdTimer.stop();
            SignalLogger.writeString("state", "none");
        }
    }

    @Override
    protected void stateExit() {
        if (getState().name().startsWith("SYSID_")) {
            stopSysId();
            sysIdTimedOut = false;
        }
    }

    @Override
    protected void runDefaultState() {
        stopSysId();
        Logger.recordOutput(SUBSYSTEM_NAME + "/Outputs/State", getState().getStateString());
    }

    @AutoLogOutput(key = SUBSYSTEM_NAME+"/OdometryPose")
    public Pose2d getPose() {
        return swerveDrivePoseEstimator.getEstimatedPosition();
    }

    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds, Matrix<N3, N1> visionMeasurementStdDevs) {
        swerveDrivePoseEstimator.addVisionMeasurement(visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
    }
}
