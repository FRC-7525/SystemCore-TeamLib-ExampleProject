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
    /** Enable live tuning independently for each subsystem. Keep disabled for competition. */
    public static final class Tuning {
        /** Runtime test/tuning modes. Utility OpModes manage these flags. */
        public static volatile boolean DRIVE = false;
        public static volatile boolean ELEVATOR = false;
        public static volatile boolean CORALER = false;
        public static volatile boolean PASSTHROUGH = false;
        public static volatile boolean MANAGER = false;
        public static volatile boolean VISION = false;
        public static volatile boolean SYSID_DRIVE = false;
        public static volatile boolean SYSID_ELEVATOR = false;

        public static boolean elevatorEnabled() { return ELEVATOR; }
        public static boolean coralerEnabled() { return CORALER; }
        public static boolean passthroughEnabled() { return PASSTHROUGH; }
        public static boolean managerEnabled() { return MANAGER; }

        public static void setElevator(boolean enabled) { ELEVATOR = enabled; }
        public static void setDrive(boolean enabled) { DRIVE = enabled; }
        public static void setCoraler(boolean enabled) { CORALER = enabled; }
        public static void setPassthrough(boolean enabled) { PASSTHROUGH = enabled; }
        public static void setManager(boolean enabled) { MANAGER = enabled; }
        public static void setVision(boolean enabled) { VISION = enabled; }
        public static void setSysIdDrive(boolean enabled) { SYSID_DRIVE = enabled; }
        public static void setSysIdElevator(boolean enabled) { SYSID_ELEVATOR = enabled; }

        public static void disableAll() {
            DRIVE = false;
            ELEVATOR = false;
            CORALER = false;
            PASSTHROUGH = false;
            MANAGER = false;
            VISION = false;
            SYSID_DRIVE = false;
            SYSID_ELEVATOR = false;
        }

        private Tuning() {}
    }
    public static final TalonFXConfiguration BASE_CONFIG = new TalonFXConfiguration();
    public static final int MAX_CAN_RETRIES = 5;
    public static final Time CAN_TIMEOUT = Seconds.of(0.25);
    public static final Frequency CAN_UPDATE_FREQ = Hertz.of(50.0);

    public static final class Controllers {
        public static final DualShock4Controller DRIVER_CONTROLLER = new DualShock4Controller(0);
        public static final DualShock4Controller OPERATOR_CONTROLLER = new DualShock4Controller(1);
    }
}
