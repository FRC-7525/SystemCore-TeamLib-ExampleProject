package first.subsystems.Drive;

import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;

import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;

public final class DriveConstants {
    public static final String SUBSYSTEM_NAME = "Drive";
    public static final double ODOMETRY_FREQUENCY = 250.0;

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
}
