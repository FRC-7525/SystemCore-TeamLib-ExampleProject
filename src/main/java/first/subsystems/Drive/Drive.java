package first.subsystems.Drive;

import static first.subsystems.Drive.TunerConstants.kSpeedAt12Volts;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team7525.subsystem.RogueSubsystem;
import org.wpilib.driverstation.XboxController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

import first.GlobalConstants.RobotMode;
import first.subsystems.Drive.DriveConstants.PhysicalConstants;
import static first.GlobalConstants.ROBOT_MODE;


public class Drive extends RogueSubsystem<DriveStates> {
    private static Drive instance;
    private final DriveIO io;
    private final DriveIOInputsAutoLogged inputs;
    private boolean odometryInitialized = false;
    private final SwerveDrivePoseEstimator swerveDrivePoseEstimator;
    private final XboxController controller = new XboxController(0);
    
    private Drive(DriveIO io) {
        super("Drive", DriveStates.MANUAL_OPEN_LOOP_FIELD);
        this.io = io;
        inputs = new DriveIOInputsAutoLogged();
        swerveDrivePoseEstimator = new SwerveDrivePoseEstimator(SwerveConstants.KINEMATICS, Rotation2d.ZERO, SwerveConstants.ZERO_MODULE_POSITIONS, new Pose2d());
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
        state.runState();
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

    public void runRobotRelativeOpenLoopManual() {
        io.driveRobotRelative(
            new ChassisVelocities(
                Math.pow(controller.getLeftY(), 3) * kSpeedAt12Volts.in(MetersPerSecond), 
                Math.pow(controller.getLeftX(), 3) * kSpeedAt12Volts.in(MetersPerSecond), 
                Math.pow(controller.getRightX(), 3) * kSpeedAt12Volts.in(MetersPerSecond) / PhysicalConstants.DRIVEBASE_RADIUS.in(Meters)
            )
        );
    }

    public void runFieldRelativeOpenLoopManual() {
        io.driveFieldRelative(
            new ChassisVelocities(
                Math.pow(controller.getLeftY(), 3) * kSpeedAt12Volts.in(MetersPerSecond), 
                Math.pow(controller.getLeftX(), 3) * kSpeedAt12Volts.in(MetersPerSecond), 
                Math.pow(controller.getRightX(), 3) * kSpeedAt12Volts.in(MetersPerSecond) / PhysicalConstants.DRIVEBASE_RADIUS.in(Meters)
            )
        );
    }

    public void runSnakeDriveManual() {
        io.driveFieldRelativeFacing(
            new ChassisVelocities(
                Math.pow(controller.getLeftY(), 3) * kSpeedAt12Volts.in(MetersPerSecond), 
                Math.pow(controller.getLeftX(), 3) * kSpeedAt12Volts.in(MetersPerSecond), 
                0.0
            ),
            Rotation2d.fromRadians(Math.atan2(controller.getRightY(), controller.getRightX()))
        );
    }

    public void runPrecisionManual() {
        io.driveFieldRelative(
            new ChassisVelocities(
                Math.pow(controller.getLeftY(), 3) * kSpeedAt12Volts.in(MetersPerSecond) / 2.0, 
                Math.pow(controller.getLeftX(), 3) * kSpeedAt12Volts.in(MetersPerSecond) / 2.0, 
                Math.pow(controller.getRightX(), 3) * kSpeedAt12Volts.in(MetersPerSecond) / PhysicalConstants.DRIVEBASE_RADIUS.in(Meters) / 3.0
            )
        );
    }

    public void stop() {
        io.driveRobotRelative(new ChassisVelocities());
    }

    @AutoLogOutput
    public Pose2d getPose() {
        return swerveDrivePoseEstimator.getEstimatedPosition();
    }

    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds, Matrix<N3, N1> visionMeaseurementStdDevs) {
        swerveDrivePoseEstimator.addVisionMeasurement(visionRobotPoseMeters, timestampSeconds, visionMeaseurementStdDevs);
    }
}
