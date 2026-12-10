package first.subsystems.Vision;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

public class VisionConstants {
    // AprilTag layout
    public static Field APRIL_TAG_LAYOUT =
        Field.loadField(Fields.DEFAULT_FIELD);

    // Camera names, must match names configured on coprocessor
    public static final String FRONT_LEFT_CAMERA_NAME = "camera_0";
    public static final String FRONT_RIGHT_CAMERA_NAME = "camera_1";

    // Robot to camera transforms
    // TODO: Measure and confirm these transforms on the physical robot.
    public static final Transform3d ROBOT_TO_FRONT_LEFT_CAMERA =
        new Transform3d(0.2, 0.0, 0.2, new Rotation3d(0.0, -0.4, 0.0));
    public static final Transform3d ROBOT_TO_FRONT_RIGHT_CAMERA =
        new Transform3d(-0.2, 0.0, 0.2, new Rotation3d(0.0, -0.4, Math.PI));

    // Basic filtering thresholds
    public static double MAX_AMBIGUITY = 0.3;
    public static double MAX_Z_ERROR = 0.75;

    // Standard deviation baselines, for 1 meter distance and 1 tag
    // (Adjusted automatically based on distance and # of tags)
    public static double LINEAR_STD_DEV_BASELINE = 0.02; // Meters
    public static double ANGULAR_STD_DEV_BASELINE = 0.06; // Radians

    // Standard deviation multipliers for each camera
    // (Adjust to trust some cameras more than others)
    public static double[] CAMERA_STD_DEV_FACTORS =
        new double[] {
            1.0, // Camera 0
            1.0 // Camera 1
        };

    // Multipliers to apply for MegaTag 2 observations
    public static double LINEAR_STD_DEV_MEGATAG2_FACTOR = 0.5; // More stable than full 3D solve
    public static double ANGULAR_STD_DEV_MEGATAG2_FACTOR =
        Double.POSITIVE_INFINITY; // No rotation data available
}
