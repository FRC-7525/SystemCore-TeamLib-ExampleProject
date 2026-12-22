package first;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.team7525.subsystem.opmodes.OpModeContext;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.XboxControllerSim;
import org.wpilib.driverstation.RobotState;

import first.subsystems.Manager.TestControls;
import first.subsystems.Drive.Drive;
import first.subsystems.Drive.DriveStates;
import first.subsystems.Elevator.Elevator;
import first.subsystems.Elevator.ElevatorStates;

/** Simulates the Driver Station and controllers to check broader robot behavior. */
class SimulatedRobotBehaviorTest {
    private XboxControllerSim testSim;

    @BeforeAll
    static void initializeHal() {
        assertTrue(HAL.initialize(), "WPILib HAL should initialize for simulated tests");
    }

    @BeforeEach
    void setup() {
        DriverStationSim.resetData();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();

        OpModeContext.setActiveScope(OpModeContext.Scope.NONE);
        GlobalConstants.Tuning.disableAll();

        testSim = new XboxControllerSim(3);
        TestControls.getInstance().emergencyStop();
    }

    @AfterEach
    void teardown() {
        TestControls.getInstance().emergencyStop();
        OpModeContext.setActiveScope(OpModeContext.Scope.NONE);
        GlobalConstants.Tuning.disableAll();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    @Test
    void disabledRobotDoesNotAcceptHeldTestControls() {
        OpModeContext.setActiveScope(OpModeContext.Scope.SYSID);
        GlobalConstants.Tuning.setSysIdElevator(true);

        testSim.setAButton(true);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        TestControls.getInstance().update();

        assertFalse(TestControls.getInstance().isActive());
        assertEquals(ElevatorStates.IDLE, Elevator.getInstance().getState());
    }

    @Test
    void enabledElevatorSysIdControlAppliesAndReleasesCorrectly() {
        OpModeContext.setActiveScope(OpModeContext.Scope.SYSID);
        GlobalConstants.Tuning.setSysIdElevator(true);

        Elevator elevator = Elevator.getInstance();
        assertEquals(ElevatorStates.IDLE, elevator.getState());

        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        assertTrue(RobotState.isEnabled());

        testSim.setAButton(true);
        DriverStationSim.notifyNewData();
        TestControls.getInstance().update();
        assertTrue(TestControls.getInstance().isActive());
        assertEquals(ElevatorStates.SYSID_QUASISTATIC_FORWARD, elevator.getState());

        testSim.setAButton(false);
        DriverStationSim.notifyNewData();
        TestControls.getInstance().update();
        assertFalse(TestControls.getInstance().isActive());
        assertEquals(ElevatorStates.IDLE, elevator.getState());
    }

    @Test
    void switchingSysIdMechanismsRestoresThePreviousMechanism() {
        OpModeContext.setActiveScope(OpModeContext.Scope.SYSID);
        GlobalConstants.Tuning.setSysIdDrive(true);
        GlobalConstants.Tuning.setSysIdElevator(true);
        Drive drive = Drive.getInstance();
        Elevator elevator = Elevator.getInstance();

        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();

        testSim.setDpadUpButton(true);
        DriverStationSim.notifyNewData();
        TestControls.getInstance().update();
        assertEquals(DriveStates.SYSID_QUASISTATIC_FORWARD, drive.getState());

        testSim.setDpadUpButton(false);
        testSim.setAButton(true);
        DriverStationSim.notifyNewData();
        TestControls.getInstance().update();

        assertEquals(DriveStates.DISABLED, drive.getState());
        assertEquals(ElevatorStates.SYSID_QUASISTATIC_FORWARD, elevator.getState());

        testSim.setAButton(false);
        DriverStationSim.notifyNewData();
        TestControls.getInstance().update();
        assertEquals(DriveStates.DISABLED, drive.getState());
        assertEquals(ElevatorStates.IDLE, elevator.getState());
    }

    @Test
    void elevatorTuningControlRequiresTuningScopeAndEnabledRobot() {
        OpModeContext.setActiveScope(OpModeContext.Scope.SYSID);
        GlobalConstants.Tuning.setElevator(true);
        Elevator elevator = Elevator.getInstance();

        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        testSim.setLeftBumperButton(true);
        DriverStationSim.notifyNewData();
        TestControls.getInstance().update();

        assertFalse(TestControls.getInstance().isActive());
        assertEquals(ElevatorStates.IDLE, elevator.getState());

        OpModeContext.setActiveScope(OpModeContext.Scope.TUNING);
        TestControls.getInstance().update();
        assertTrue(TestControls.getInstance().isActive());
        assertEquals(ElevatorStates.SETPOINT_OVERRIDE, elevator.getState());

        testSim.setLeftBumperButton(false);
        DriverStationSim.notifyNewData();
        TestControls.getInstance().update();
        assertEquals(ElevatorStates.IDLE, elevator.getState());
    }

    @Test
    void emergencyStopReturnsAllMechanismsToSafeStates() {
        OpModeContext.setActiveScope(OpModeContext.Scope.SYSID);
        GlobalConstants.Tuning.setSysIdDrive(true);

        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        testSim.setDpadUpButton(true);
        DriverStationSim.notifyNewData();
        TestControls.getInstance().update();

        assertEquals(DriveStates.SYSID_QUASISTATIC_FORWARD, Drive.getInstance().getState());

        TestControls.getInstance().emergencyStop();

        assertFalse(TestControls.getInstance().isActive());
        assertEquals(DriveStates.DISABLED, Drive.getInstance().getState());
        assertEquals(ElevatorStates.IDLE, Elevator.getInstance().getState());
    }
}
