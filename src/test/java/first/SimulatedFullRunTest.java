package first;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Volts;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.team7525.subsystem.opmodes.OpModeContext;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.DualShock4ControllerSim;
import org.wpilib.simulation.XboxControllerSim;

import first.subsystems.Coraler.Coraler;
import first.subsystems.Coraler.CoralerConstants.OutputVoltageConfiguration;
import first.subsystems.Coraler.CoralerStates;
import first.subsystems.Elevator.Elevator;
import first.subsystems.Elevator.ElevatorConstants.ControlsConfiguration.SysIDConstants;
import first.subsystems.Elevator.ElevatorConstants.MechanicalConfiguration;
import first.subsystems.Elevator.ElevatorConstants.SetpointConfiguration;
import first.subsystems.Elevator.ElevatorStates;
import first.subsystems.Manager.Manager;
import first.subsystems.Manager.ManagerStates;
import first.subsystems.Manager.TestControls;
import first.subsystems.Passthrough.Passthrough;
import first.subsystems.Passthrough.PassthroughConstants.VoltageConfiguration;
import first.subsystems.Passthrough.PassthroughStates;

/** Exercises real robot-loop sequencing with simulated controllers, sensors, and subsystem IO. */
class SimulatedFullRunTest {
    private static final double MAX_TEST_DURATION_SECONDS = 1.0;

    private DualShock4ControllerSim driverSim;
    private DualShock4ControllerSim operatorSim;
    private XboxControllerSim testControllerSim;
    private Supersystem supersystem;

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
        operatorSim = new DualShock4ControllerSim(1);
        testControllerSim = new XboxControllerSim(3);
        supersystem = Supersystem.getInstance();

        TestControls.getInstance().emergencyStop();
        Manager.getInstance().setState(ManagerStates.IDLE);
        Coraler.getInstance().setSimulatedBeamBreakDetected(false);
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
    void competitionIntakeSensorAndScoringRequestRunThroughRobotLoop() {
        OpModeContext.setActiveScope(OpModeContext.Scope.COMPETITION);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        assertTrue(RobotState.isEnabled());

        // Select level one and press intake from the driver controller.
        operatorSim.setTriangleButton(true);
        driverSim.setCrossButton(true);
        DriverStationSim.notifyNewData();
        runRobotFor(MAX_TEST_DURATION_SECONDS / 10.0);
        assertEquals(ManagerStates.INTAKING, Manager.getInstance().getState());
        assertEquals(CoralerStates.INTAKING, Coraler.getInstance().getState());
        assertEquals(PassthroughStates.INTAKING, Passthrough.getInstance().getState());
        assertEquals(
            OutputVoltageConfiguration.INTAKING_VOLTAGE.in(Volts),
            Coraler.getInstance().getAppliedVoltageVolts(),
            1e-6
        );
        assertEquals(
            VoltageConfiguration.INTAKING_VOLTAGE.in(Volts),
            Passthrough.getInstance().getAppliedVoltageVolts(),
            1e-6
        );

        // Release buttons, then simulate a coral entering the beam-break sensor.
        operatorSim.setTriangleButton(false);
        driverSim.setCrossButton(false);
        Coraler.getInstance().setSimulatedBeamBreakDetected(true);
        DriverStationSim.notifyNewData();
        runRobotFor(MAX_TEST_DURATION_SECONDS);

        assertTrue(Coraler.getInstance().isBeamBreakDetected());
        assertEquals(ManagerStates.TRANSITION_L1, Manager.getInstance().getState());
        assertEquals(CoralerStates.HOLDING, Coraler.getInstance().getState());
        assertEquals(PassthroughStates.IDLE, Passthrough.getInstance().getState());
        assertEquals(ElevatorStates.L1, Elevator.getInstance().getState());

        // Output sensors are sampled by the next robot loop after the state action runs.
        runRobotFor(GlobalConstants.LOOP_PERIOD * 3);
        assertEquals(
            OutputVoltageConfiguration.HOLDING_VOLTAGE.in(Volts),
            Coraler.getInstance().getAppliedVoltageVolts(),
            1e-6
        );
        assertEquals(
            VoltageConfiguration.IDLE_VOLTAGE.in(Volts),
            Passthrough.getInstance().getAppliedVoltageVolts(),
            1e-6
        );

        Elevator elevator = Elevator.getInstance();
        assertEquals(SetpointConfiguration.L1_HEIGHT.in(Meters), elevator.getRequestedPositionMeters(), 1e-6);
        assertTrue(Double.isFinite(elevator.getPositionMeters()));
        assertTrue(Double.isFinite(elevator.getVelocityMetersPerSecond()));
        assertTrue(
            elevator.getPositionMeters() >= MechanicalConfiguration.MIN_HEIGHT.in(Meters)
                && elevator.getPositionMeters() <= MechanicalConfiguration.MAX_HEIGHT.in(Meters),
            "Simulated elevator position should remain within configured travel"
        );
    }

    @Test
    void elevatorSysIdButtonCommandsConfiguredVoltageAndMovesTheSimulatedMechanism() {
        OpModeContext.setActiveScope(OpModeContext.Scope.SYSID);
        GlobalConstants.Tuning.setSysIdElevator(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        assertTrue(RobotState.isEnabled());

        Elevator elevator = Elevator.getInstance();
        double startingPosition = elevator.getPositionMeters();
        testControllerSim.setXButton(true); // Dynamic forward elevator characterization.
        DriverStationSim.notifyNewData();
        runRobotFor(MAX_TEST_DURATION_SECONDS / 2.0);

        assertEquals(ElevatorStates.SYSID_DYNAMIC_FORWARD, elevator.getState());
        assertTrue(elevator.getAppliedVoltageVolts() > 0.0);
        assertTrue(
            elevator.getAppliedVoltageVolts() <= SysIDConstants.STEP_VOLTS,
            "Applied test voltage must not exceed the configured SysId step"
        );
        assertTrue(elevator.getPositionMeters() > startingPosition);
        assertTrue(Double.isFinite(elevator.getVelocityMetersPerSecond()));
        assertNull(elevator.getRequestedPositionMeters());

        testControllerSim.setXButton(false);
        DriverStationSim.notifyNewData();
        runRobotFor(GlobalConstants.LOOP_PERIOD * 3);
        assertFalse(TestControls.getInstance().isActive());
    }

    private void runRobotFor(double durationSeconds) {
        long deadlineNanos = System.nanoTime() + (long) (durationSeconds * 1_000_000_000L);
        do {
            DriverStationSim.notifyNewData();
            supersystem.periodic();
            try {
                Thread.sleep((long) (GlobalConstants.LOOP_PERIOD * 1_000));
            } catch (InterruptedException exception) {
                Thread.currentThread().interrupt();
                throw new AssertionError("Interrupted while advancing simulated robot loops", exception);
            }
        } while (System.nanoTime() < deadlineNanos);
    }
}
