package first.subsystems.Manager;

import java.util.function.BooleanSupplier;

import org.team7525.subsystem.RogueSubsystem;
import org.team7525.subsystem.opmodes.OpModeContext;

import first.GlobalConstants.Controllers;
import first.subsystems.Coraler.Coraler;
import first.subsystems.Elevator.Elevator;
import first.subsystems.Passthrough.Passthrough;
import static first.subsystems.Manager.ManagerConstants.SUBSYSTEM_NAME;

/**
 * Coordinates the normal scoring state machine. Test-control states are handled by TestControls,
 * and the triggers below are scoped to the Competition OpMode.
 */
public class Manager extends RogueSubsystem<ManagerStates> {
    private static Manager instance;
    private ManagerStates requestedScoringState = ManagerStates.TRANSITION_L1;
    private boolean idleOverridePressed;

    private Manager() {
        super(SUBSYSTEM_NAME, ManagerStates.IDLE);
        setupTriggers();
    }

    public static Manager getInstance() {
        if (instance == null) instance = new Manager();
        return instance;
    }

    @Override
    public void periodic() {
        idleOverridePressed = Controllers.DRIVER_CONTROLLER.getL1ButtonPressed();
        if (idleOverridePressed) setState(ManagerStates.IDLE);
        updateRequestedScoringState();
        super.periodic();
    }

    @Override
    protected void runDefaultState() {
        if (TestControls.getInstance().isActive()) return;

        if (!OpModeContext.isActive(OpModeContext.Scope.COMPETITION)) {
            if (getState() != ManagerStates.IDLE) setState(ManagerStates.IDLE);
            Coraler.getInstance().setState(ManagerStates.IDLE.getCoralerState());
            Passthrough.getInstance().setState(ManagerStates.IDLE.getPassthroughState());
            Elevator.getInstance().setState(ManagerStates.IDLE.getElevatorState());
            return;
        }

        Coraler.getInstance().setState(getState().getCoralerState());
        Passthrough.getInstance().setState(getState().getPassthroughState());
        Elevator.getInstance().setState(getState().getElevatorState());
    }

    public void setupTriggers() {
        addScopedTrigger(ManagerStates.IDLE, ManagerStates.INTAKING,
            () -> !idleOverridePressed
                && Controllers.DRIVER_CONTROLLER.getCrossButtonPressed());
        addScopedTrigger(ManagerStates.INTAKING, ManagerStates.IDLE,
            Controllers.DRIVER_CONTROLLER::getCrossButtonPressed);

        addScopedTrigger(ManagerStates.INTAKING, ManagerStates.TRANSITION_L1,
            () -> Coraler.getInstance().isBeamBreakDetected()
                && requestedScoringState == ManagerStates.TRANSITION_L1);
        addScopedTrigger(ManagerStates.INTAKING, ManagerStates.TRANSITION_L2,
            () -> Coraler.getInstance().isBeamBreakDetected()
                && requestedScoringState == ManagerStates.TRANSITION_L2);
        addScopedTrigger(ManagerStates.INTAKING, ManagerStates.TRANSITION_L3,
            () -> Coraler.getInstance().isBeamBreakDetected()
                && requestedScoringState == ManagerStates.TRANSITION_L3);
        addScopedTrigger(ManagerStates.INTAKING, ManagerStates.TRANSITION_L4,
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

    private void addScopedTrigger(ManagerStates start, ManagerStates end, BooleanSupplier condition) {
        addTrigger(start, end, () ->
            !TestControls.getInstance().isActive()
                && OpModeContext.isActive(OpModeContext.Scope.COMPETITION)
                && condition.getAsBoolean());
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
        addScopedTrigger(transitionState, ManagerStates.IDLE,
            Controllers.DRIVER_CONTROLLER::getCrossButtonPressed);
        addScopedTrigger(transitionState, ManagerStates.TRANSITION_L1,
            () -> requestedScoringState == ManagerStates.TRANSITION_L1
                && transitionState != ManagerStates.TRANSITION_L1);
        addScopedTrigger(transitionState, ManagerStates.TRANSITION_L2,
            () -> requestedScoringState == ManagerStates.TRANSITION_L2
                && transitionState != ManagerStates.TRANSITION_L2);
        addScopedTrigger(transitionState, ManagerStates.TRANSITION_L3,
            () -> requestedScoringState == ManagerStates.TRANSITION_L3
                && transitionState != ManagerStates.TRANSITION_L3);
        addScopedTrigger(transitionState, ManagerStates.TRANSITION_L4,
            () -> requestedScoringState == ManagerStates.TRANSITION_L4
                && transitionState != ManagerStates.TRANSITION_L4);
        addScopedTrigger(transitionState, scoringState, Elevator.getInstance()::isAtSetpoint);
    }

    private void addScoringTriggers(ManagerStates scoringState) {
        addScopedTrigger(scoringState, ManagerStates.IDLE,
            () -> !Coraler.getInstance().isBeamBreakDetected());
        addScopedTrigger(scoringState, ManagerStates.INTAKING,
            Controllers.DRIVER_CONTROLLER::getCrossButtonPressed);
    }
}
