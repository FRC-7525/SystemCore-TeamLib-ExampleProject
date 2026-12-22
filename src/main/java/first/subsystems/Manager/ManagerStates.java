package first.subsystems.Manager;

import org.team7525.subsystem.SubsystemStates;

import first.subsystems.Coraler.CoralerStates;
import first.subsystems.Elevator.ElevatorStates;
import first.subsystems.Passthrough.PassthroughStates;

public enum ManagerStates implements SubsystemStates {
    IDLE(CoralerStates.IDLE, PassthroughStates.IDLE, ElevatorStates.IDLE),
    INTAKING(CoralerStates.INTAKING, PassthroughStates.INTAKING, ElevatorStates.IDLE),
    TRANSITION_L1(CoralerStates.HOLDING, PassthroughStates.IDLE, ElevatorStates.L1),
    TRANSITION_L2(CoralerStates.HOLDING, PassthroughStates.IDLE, ElevatorStates.L2),
    TRANSITION_L3(CoralerStates.HOLDING, PassthroughStates.IDLE, ElevatorStates.L3),
    TRANSITION_L4(CoralerStates.HOLDING, PassthroughStates.IDLE, ElevatorStates.L4),
    SCORING_L1(CoralerStates.OUTTAKING, PassthroughStates.IDLE, ElevatorStates.L1),
    SCORING_L2(CoralerStates.OUTTAKING, PassthroughStates.IDLE, ElevatorStates.L2),
    SCORING_L3(CoralerStates.OUTTAKING, PassthroughStates.IDLE, ElevatorStates.L3),
    SCORING_L4(CoralerStates.OUTTAKING, PassthroughStates.IDLE, ElevatorStates.L4);

    private final String stateString;
    private final CoralerStates coralerState;
    private final PassthroughStates passthroughState;
    private final ElevatorStates elevatorState;

    ManagerStates(CoralerStates coralerState, PassthroughStates passthroughState, ElevatorStates elevatorState) {
        this.stateString = name();
        this.coralerState = coralerState;
        this.passthroughState = passthroughState;
        this.elevatorState = elevatorState;
    }

    @Override
    public String getStateString() {
        return stateString;
    }

    public CoralerStates getCoralerState() {
        return coralerState;
    }

    public PassthroughStates getPassthroughState() {
        return passthroughState;
    }

    public ElevatorStates getElevatorState() {
        return elevatorState;
    }
}
