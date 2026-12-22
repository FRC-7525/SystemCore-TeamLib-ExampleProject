package first;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.team7525.subsystem.opmodes.OpModeContext;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.DualShock4ControllerSim;

import first.subsystems.Coraler.Coraler;
import first.subsystems.Coraler.CoralerStates;
import first.subsystems.Elevator.Elevator;
import first.subsystems.Elevator.ElevatorStates;
import first.subsystems.Manager.Manager;
import first.subsystems.Manager.ManagerStates;
import first.subsystems.Passthrough.Passthrough;
import first.subsystems.Passthrough.PassthroughStates;

/** Focused simulation tests for competition-only Manager behavior and safe fallback states. */
class ManagerScopeBehaviorTest {
    private DualShock4ControllerSim driverSim;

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
        driverSim = new DualShock4ControllerSim(0);

        Manager.getInstance().setState(ManagerStates.IDLE);
        Coraler.getInstance().setSimulatedBeamBreakDetected(false);
    }

    @AfterEach
    void teardown() {
        OpModeContext.setActiveScope(OpModeContext.Scope.NONE);
        GlobalConstants.Tuning.disableAll();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    @Test
    void competitionTriggersAreBlockedOutsideCompetitionScope() {
        OpModeContext.setActiveScope(OpModeContext.Scope.TUNING);
        Manager manager = Manager.getInstance();

        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        driverSim.setCrossButton(true);
        DriverStationSim.notifyNewData();
        manager.periodic();
        assertEquals(ManagerStates.IDLE, manager.getState());

        OpModeContext.setActiveScope(OpModeContext.Scope.COMPETITION);
        manager.periodic();
        assertEquals(ManagerStates.INTAKING, manager.getState());
    }

    @Test
    void managerForcesMechanismsSafeOutsideCompetitionScope() {
        OpModeContext.setActiveScope(OpModeContext.Scope.TUNING);
        Manager manager = Manager.getInstance();
        manager.setState(ManagerStates.SCORING_L4);

        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        manager.periodic();

        assertEquals(ManagerStates.IDLE, manager.getState());
        assertEquals(CoralerStates.IDLE, Coraler.getInstance().getState());
        assertEquals(PassthroughStates.IDLE, Passthrough.getInstance().getState());
        assertEquals(ElevatorStates.IDLE, Elevator.getInstance().getState());
    }
}