package first;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Volts;

import org.junit.jupiter.api.Test;

import first.subsystems.Coraler.CoralerStates;
import first.subsystems.Elevator.ElevatorStates;
import first.subsystems.Manager.ManagerStates;
import first.subsystems.Passthrough.PassthroughStates;
import first.subsystems.Elevator.ElevatorConstants.SetpointConfiguration;
import first.subsystems.Coraler.CoralerConstants.OutputVoltageConfiguration;
import first.subsystems.Passthrough.PassthroughConstants.VoltageConfiguration;

/** Checks the agreed mechanism outputs for each normal robot state. */
class StateMappingBehaviorTest {
    @Test
    void elevatorScoringStatesHaveDistinctSafeTargets() {
        assertEquals(SetpointConfiguration.L1_HEIGHT.in(Meters), ManagerStates.TRANSITION_L1.getElevatorState().getDistance().in(Meters), 1e-6);
        assertEquals(SetpointConfiguration.L2_HEIGHT.in(Meters), ManagerStates.TRANSITION_L2.getElevatorState().getDistance().in(Meters), 1e-6);
        assertEquals(SetpointConfiguration.L3_HEIGHT.in(Meters), ManagerStates.TRANSITION_L3.getElevatorState().getDistance().in(Meters), 1e-6);
        assertEquals(SetpointConfiguration.L4_HEIGHT.in(Meters), ManagerStates.TRANSITION_L4.getElevatorState().getDistance().in(Meters), 1e-6);
    }

    @Test
    void idleAndIntakeManagerStatesCoordinateSubsystemOutputs() {
        assertEquals(CoralerStates.IDLE, ManagerStates.IDLE.getCoralerState());
        assertEquals(PassthroughStates.IDLE, ManagerStates.IDLE.getPassthroughState());
        assertEquals(ElevatorStates.IDLE, ManagerStates.IDLE.getElevatorState());

        assertEquals(CoralerStates.INTAKING, ManagerStates.INTAKING.getCoralerState());
        assertEquals(PassthroughStates.INTAKING, ManagerStates.INTAKING.getPassthroughState());
        assertEquals(ElevatorStates.IDLE, ManagerStates.INTAKING.getElevatorState());
    }

    @Test
    void coralAndPassthroughNormalVoltagesRemainSeparatedFromOverrides() {
        assertEquals(OutputVoltageConfiguration.INTAKING_VOLTAGE.in(Volts), CoralerStates.INTAKING.getVoltage().in(Volts), 1e-6);
        assertEquals(OutputVoltageConfiguration.OUTTAKING_VOLTAGE.in(Volts), CoralerStates.OUTTAKING.getVoltage().in(Volts), 1e-6);
        assertEquals(OutputVoltageConfiguration.HOLDING_VOLTAGE.in(Volts), CoralerStates.HOLDING.getVoltage().in(Volts), 1e-6);
        assertEquals(OutputVoltageConfiguration.IDLE_VOLTAGE.in(Volts), CoralerStates.IDLE.getVoltage().in(Volts), 1e-6);

        assertEquals(VoltageConfiguration.INTAKING_VOLTAGE.in(Volts), PassthroughStates.INTAKING.getVoltage().in(Volts), 1e-6);
        assertEquals(VoltageConfiguration.IDLE_VOLTAGE.in(Volts), PassthroughStates.IDLE.getVoltage().in(Volts), 1e-6);
    }
}
