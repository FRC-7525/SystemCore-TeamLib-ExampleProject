package first.subsystems.Elevator;

import static org.wpilib.units.Units.MetersPerSecond;
import static first.subsystems.Elevator.ElevatorConstants.SetpointConfiguration.*;
import org.team7525.subsystem.SubsystemStates;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

public enum ElevatorStates implements SubsystemStates {
    IDLE(L1_HEIGHT, MetersPerSecond.of(0)),
    L1(L1_HEIGHT, MetersPerSecond.of(0)),
    L2(L2_HEIGHT, MetersPerSecond.of(0)),
    L3(L3_HEIGHT, MetersPerSecond.of(0)),
    L4(L4_HEIGHT, MetersPerSecond.of(0)),
    ZEROING(),
    MANUAL_CONTROL(),
    SYSID();

    private final String stateString;
    private final Distance distance;
    private final LinearVelocity linearVelocity;

    ElevatorStates(Distance distance, LinearVelocity linearVelocity) { // TODO: Why LinearVelocity?
        this.distance = distance;
        this.linearVelocity = linearVelocity;
        this.stateString = this.name();
    }

    ElevatorStates() {
        this.distance = null;
        this.linearVelocity = null;
        this.stateString = this.name();
    }

    public Distance getDistance() {
        return this.distance;
    }

    public LinearVelocity getLinearVelocity() {
        return this.linearVelocity;
    }

    @Override
    public String getStateString() {
        return this.stateString;
    }
    
}
