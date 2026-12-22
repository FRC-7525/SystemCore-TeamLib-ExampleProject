package first.subsystems.Manager;

import first.GlobalConstants.Tuning;
import first.subsystems.Coraler.Coraler;
import first.subsystems.Coraler.CoralerStates;
import first.subsystems.Drive.Drive;
import first.subsystems.Drive.DriveStates;
import first.subsystems.Elevator.Elevator;
import first.subsystems.Elevator.ElevatorStates;
import first.subsystems.Passthrough.Passthrough;
import first.subsystems.Passthrough.PassthroughStates;

import org.team7525.subsystem.opmodes.OpModeContext;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.XboxController;

/**
 * Dedicated controller (port 3) for tuning and characterization test states.
 * The class saves normal mechanism states, applies one held test state, and restores them on release/disable.
 */
public final class TestControls {
    public enum TestState {
        NONE,
        SYSID_DRIVE_QUASISTATIC_FORWARD,
        SYSID_DRIVE_QUASISTATIC_REVERSE,
        SYSID_DRIVE_DYNAMIC_FORWARD,
        SYSID_DRIVE_DYNAMIC_REVERSE,
        SYSID_ELEVATOR_QUASISTATIC_FORWARD,
        SYSID_ELEVATOR_QUASISTATIC_REVERSE,
        SYSID_ELEVATOR_DYNAMIC_FORWARD,
        SYSID_ELEVATOR_DYNAMIC_REVERSE,
        TUNING_ELEVATOR,
        TUNING_CORALER,
        TUNING_PASSTHROUGH
    }

    private static TestControls instance;

    private final XboxController controller = new XboxController(3);
    private TestState activeState = TestState.NONE;
    private DriveStates previousDriveState;
    private ElevatorStates previousElevatorState;
    private CoralerStates previousCoralerState;
    private PassthroughStates previousPassthroughState;

    private TestControls() {}

    public static TestControls getInstance() {
        if (instance == null) instance = new TestControls();
        return instance;
    }

    public boolean isActive() {
        return activeState != TestState.NONE;
    }

    /** Run before subsystem periodic methods so test states are applied for the same cycle. */
    public void update() {
        TestState requested = RobotState.isEnabled() ? getRequestedState() : TestState.NONE;

        if (requested == TestState.NONE) {
            if (isActive()) restorePreviousStates();
            return;
        }

        if (isActive() && requested != activeState) {
            // Return the previous test target to its pre-test state before moving
            // the controller focus to a different mechanism.
            restorePreviousStates();
        }
        if (!isActive()) savePreviousStates();
        activeState = requested;
        applyActiveState(requested);
    }

    private TestState getRequestedState() {
        if (OpModeContext.isActive(OpModeContext.Scope.SYSID)) {
            if (Tuning.SYSID_DRIVE) {
                if (controller.getDpadUpButton()) return TestState.SYSID_DRIVE_QUASISTATIC_FORWARD;
                if (controller.getDpadDownButton()) return TestState.SYSID_DRIVE_QUASISTATIC_REVERSE;
                if (controller.getDpadLeftButton()) return TestState.SYSID_DRIVE_DYNAMIC_FORWARD;
                if (controller.getDpadRightButton()) return TestState.SYSID_DRIVE_DYNAMIC_REVERSE;
            }
            if (Tuning.SYSID_ELEVATOR) {
                if (controller.getAButton()) return TestState.SYSID_ELEVATOR_QUASISTATIC_FORWARD;
                if (controller.getBButton()) return TestState.SYSID_ELEVATOR_QUASISTATIC_REVERSE;
                if (controller.getXButton()) return TestState.SYSID_ELEVATOR_DYNAMIC_FORWARD;
                if (controller.getYButton()) return TestState.SYSID_ELEVATOR_DYNAMIC_REVERSE;
            }
        }

        if (OpModeContext.isActive(OpModeContext.Scope.TUNING)) {
            if (Tuning.ELEVATOR && controller.getLeftBumperButton()) return TestState.TUNING_ELEVATOR;
            if (Tuning.CORALER && controller.getRightBumperButton()) return TestState.TUNING_CORALER;
            if (Tuning.PASSTHROUGH && controller.getLeftStickButton()) return TestState.TUNING_PASSTHROUGH;
        }

        return TestState.NONE;
    }

    private void savePreviousStates() {
        previousDriveState = Drive.getInstance().getState();
        previousElevatorState = Elevator.getInstance().getState();
        previousCoralerState = Coraler.getInstance().getState();
        previousPassthroughState = Passthrough.getInstance().getState();
    }

    private void applyActiveState(TestState state) {
        switch (state) {
            case SYSID_DRIVE_QUASISTATIC_FORWARD -> Drive.getInstance().setState(DriveStates.SYSID_QUASISTATIC_FORWARD);
            case SYSID_DRIVE_QUASISTATIC_REVERSE -> Drive.getInstance().setState(DriveStates.SYSID_QUASISTATIC_REVERSE);
            case SYSID_DRIVE_DYNAMIC_FORWARD -> Drive.getInstance().setState(DriveStates.SYSID_DYNAMIC_FORWARD);
            case SYSID_DRIVE_DYNAMIC_REVERSE -> Drive.getInstance().setState(DriveStates.SYSID_DYNAMIC_REVERSE);
            case SYSID_ELEVATOR_QUASISTATIC_FORWARD -> Elevator.getInstance().setState(ElevatorStates.SYSID_QUASISTATIC_FORWARD);
            case SYSID_ELEVATOR_QUASISTATIC_REVERSE -> Elevator.getInstance().setState(ElevatorStates.SYSID_QUASISTATIC_REVERSE);
            case SYSID_ELEVATOR_DYNAMIC_FORWARD -> Elevator.getInstance().setState(ElevatorStates.SYSID_DYNAMIC_FORWARD);
            case SYSID_ELEVATOR_DYNAMIC_REVERSE -> Elevator.getInstance().setState(ElevatorStates.SYSID_DYNAMIC_REVERSE);
            case TUNING_ELEVATOR -> Elevator.getInstance().setState(ElevatorStates.SETPOINT_OVERRIDE);
            case TUNING_CORALER -> Coraler.getInstance().setState(CoralerStates.VOLTAGE_OVERRIDE);
            case TUNING_PASSTHROUGH -> Passthrough.getInstance().setState(PassthroughStates.VOLTAGE_OVERRIDE);
            case NONE -> {}
        }
    }

    private void restorePreviousStates() {
        if (previousDriveState != null) Drive.getInstance().setState(previousDriveState);
        if (previousElevatorState != null) Elevator.getInstance().setState(previousElevatorState);
        if (previousCoralerState != null) Coraler.getInstance().setState(previousCoralerState);
        if (previousPassthroughState != null) Passthrough.getInstance().setState(previousPassthroughState);
        previousDriveState = null;
        previousElevatorState = null;
        previousCoralerState = null;
        previousPassthroughState = null;
        activeState = TestState.NONE;
    }

    /** Stop every test output immediately, used when the robot becomes disabled. */
    public void emergencyStop() {
        restorePreviousStates();
        Drive.getInstance().setState(DriveStates.DISABLED);
        Elevator.getInstance().setState(ElevatorStates.IDLE);
        Coraler.getInstance().setState(CoralerStates.IDLE);
        Passthrough.getInstance().setState(PassthroughStates.IDLE);
        activeState = TestState.NONE;
    }
}
