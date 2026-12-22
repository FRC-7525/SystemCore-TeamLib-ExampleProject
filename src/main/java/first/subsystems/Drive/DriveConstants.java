package first.subsystems.Drive;

import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Frequency;
import org.wpilib.units.measure.Mass;

import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;

public final class DriveConstants {
    // NOTE THAT SOME CONSTANTS ARE IN TunerConstants.java
    public static final String SUBSYSTEM_NAME = "Drive";

    public static final class PhysicalConstants {
        public static final Mass ROBOT_MASS = Kilograms.of(50);
        public static final Distance DRIVEBASE_RADIUS = 
            Meters.of(Math.max(
                Math.max(
                    Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
                    Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
                Math.max(
                    Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
                    Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)
                )
            ));
    }

    public static final class OdometryConstants {
        public static final Frequency ODOMETRY_UPDATE_FREQUENCY = Hertz.of(250);
        public static final SwerveDriveKinematics KINEMATICS =
        new SwerveDriveKinematics(
            new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
            new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
            new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
            new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)
        );

        public static final int MODULE_NUMBER = 4;

        public static final SwerveModulePosition[] ZERO_MODULE_POSITIONS = new SwerveModulePosition[] {
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition()
        };
    }

    public static final class SysIdConstants {
        public static final double RAMP_RATE_VOLTS_PER_SECOND = 1.0;
        public static final double STEP_VOLTS = 4.0;
        public static final double TIMEOUT_SECONDS = 10.0;

        private SysIdConstants() {}
    }
}
