package first;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.driverstation.DualShock4Controller;
import org.wpilib.units.measure.Frequency;
import org.wpilib.units.measure.Time;
public final class GlobalConstants {
    public enum RobotMode {
        REAL,
        SIM,
        REPLAY;
    }

    // TODO: Select REAL for robot deployment; SIM is intentionally the safe development default.
    public static final RobotMode ROBOT_MODE = RobotMode.SIM;
    public static final double LOOP_PERIOD = 0.02;
    public static final boolean TUNE_MODE = true;
    public static final TalonFXConfiguration BASE_CONFIG = new TalonFXConfiguration();
    public static final int MAX_CAN_RETRIES = 5;
    public static final Time CAN_TIMEOUT = Seconds.of(0.25);
    public static final Frequency CAN_UPDATE_FREQ = Hertz.of(50.0);

    public static final class Controllers {
        public static final DualShock4Controller DRIVER_CONTROLLER = new DualShock4Controller(0);
        public static final DualShock4Controller OPERATOR_CONTROLLER = new DualShock4Controller(1);
    }
}
