package first.subsystems.Manager;

import org.team7525.subsystem.RogueSubsystem;
import first.subsystems.Coraler.Coraler;
import first.subsystems.Elevator.Elevator;
import first.subsystems.Passthrough.Passthrough;
import first.GlobalConstants.Controllers;

public class Manager extends RogueSubsystem<ManagerStates> {
    private static Manager instance;
    private ManagerStates requestedScoringState = ManagerStates.TRANSITION_L1;
    private boolean idleOverridePressed;

    private Manager() {
        super("Manager", ManagerStates.IDLE);
        setupTriggers();
    }

    public static Manager getInstance() {
        if (instance == null) {
            instance = new Manager();
        }
        return instance;
    }

    @Override
    public void periodic() {
        // Driver L1 is the global idle override; it does not share the SysId controls.
        idleOverridePressed = Controllers.DRIVER_CONTROLLER.getL1ButtonPressed();
        if (idleOverridePressed) {
            forceIdle();
        }
        updateRequestedScoringState();
        super.periodic();
    }

    public void forceIdle() {
        setState(ManagerStates.IDLE);
    }
    
    @Override
    protected void runDefaultState() {
        Coraler.getInstance().setState(getState().getCoralerState());
        Passthrough.getInstance().setState(getState().getPassthroughState());
        Elevator.getInstance().setState(getState().getElevatorState());
    }

    public void setupTriggers() {
        addTrigger(ManagerStates.IDLE, ManagerStates.INTAKING,
            () -> !idleOverridePressed
                && Controllers.DRIVER_CONTROLLER.getCrossButtonPressed());
        addTrigger(ManagerStates.INTAKING, ManagerStates.IDLE,
            Controllers.DRIVER_CONTROLLER::getCrossButtonPressed);

        addTrigger(ManagerStates.INTAKING, ManagerStates.TRANSITION_L1,
            () -> Coraler.getInstance().isBeamBreakDetected()
                && requestedScoringState == ManagerStates.TRANSITION_L1);
        addTrigger(ManagerStates.INTAKING, ManagerStates.TRANSITION_L2,
            () -> Coraler.getInstance().isBeamBreakDetected()
                && requestedScoringState == ManagerStates.TRANSITION_L2);
        addTrigger(ManagerStates.INTAKING, ManagerStates.TRANSITION_L3,
            () -> Coraler.getInstance().isBeamBreakDetected()
                && requestedScoringState == ManagerStates.TRANSITION_L3);
        addTrigger(ManagerStates.INTAKING, ManagerStates.TRANSITION_L4,
            () -> Coraler.getInstance().isBeamBreakDetected()
                && requestedScoringState == ManagerStates.TRANSITION_L4);

        addTransitionTriggers(ManagerStates.TRANSITION_L1, ManagerStates.SCORING_L1);
        addTransitionTriggers(ManagerStates.TRANSITION_L2, ManagerStates.SCORING_L2);
        addTransitionTriggers(ManagerStates.TRANSITION_L3, ManagerStates.SCORING_L3);
        addTransitionTriggers(ManagerStates.TRANSITION_L4, ManagerStates.SCORING_L4);

        addScoringTriggers(ManagerStates.SCORING_L1);
        addScoringTriggers(ManagerStates.SCORING_L2);
        addScoringTriggers(ManagerStates.SCORING_L3);
        addScoringTriggers(ManagerStates.SCORING_L4);
    }

    private void updateRequestedScoringState() {
        if (Controllers.OPERATOR_CONTROLLER.getTriangleButtonPressed()) {
            requestedScoringState = ManagerStates.TRANSITION_L1;
        } else if (Controllers.OPERATOR_CONTROLLER.getCircleButtonPressed()) {
            requestedScoringState = ManagerStates.TRANSITION_L2;
        } else if (Controllers.OPERATOR_CONTROLLER.getCrossButtonPressed()) {
            requestedScoringState = ManagerStates.TRANSITION_L3;
        } else if (Controllers.OPERATOR_CONTROLLER.getSquareButtonPressed()) {
            requestedScoringState = ManagerStates.TRANSITION_L4;
        }
    }

    private void addTransitionTriggers(ManagerStates transitionState, ManagerStates scoringState) {
        addTrigger(transitionState, ManagerStates.IDLE,
            Controllers.DRIVER_CONTROLLER::getCrossButtonPressed);
        addTrigger(transitionState, ManagerStates.TRANSITION_L1,
            () -> requestedScoringState == ManagerStates.TRANSITION_L1
                && transitionState != ManagerStates.TRANSITION_L1);
        addTrigger(transitionState, ManagerStates.TRANSITION_L2,
            () -> requestedScoringState == ManagerStates.TRANSITION_L2
                && transitionState != ManagerStates.TRANSITION_L2);
        addTrigger(transitionState, ManagerStates.TRANSITION_L3,
            () -> requestedScoringState == ManagerStates.TRANSITION_L3
                && transitionState != ManagerStates.TRANSITION_L3);
        addTrigger(transitionState, ManagerStates.TRANSITION_L4,
            () -> requestedScoringState == ManagerStates.TRANSITION_L4
                && transitionState != ManagerStates.TRANSITION_L4);
        addTrigger(transitionState, scoringState, Elevator.getInstance()::isAtSetpoint);
    }

    private void addScoringTriggers(ManagerStates scoringState) {
        addTrigger(scoringState, ManagerStates.IDLE,
            () -> !Coraler.getInstance().isBeamBreakDetected());
        addTrigger(scoringState, ManagerStates.INTAKING,
            Controllers.DRIVER_CONTROLLER::getCrossButtonPressed);
    }
}
