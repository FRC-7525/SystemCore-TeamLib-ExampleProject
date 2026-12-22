package first.subsystems.Elevator;

import static first.subsystems.Elevator.ElevatorConstants.SetpointConfiguration.*;
import org.team7525.subsystem.SubsystemStates;
import org.wpilib.units.measure.Distance;

import lombok.Getter;

public enum ElevatorStates implements SubsystemStates {
    IDLE(L1_HEIGHT),
    L1(L1_HEIGHT),
    L2(L2_HEIGHT),
    L3(L3_HEIGHT),
    L4(L4_HEIGHT),
    ZEROING(),
    MANUAL_CONTROL(),
    SETPOINT_OVERRIDE(),
    SYSID_QUASISTATIC_FORWARD(),
    SYSID_QUASISTATIC_REVERSE(),
    SYSID_DYNAMIC_FORWARD(),
    SYSID_DYNAMIC_REVERSE();

    private @Getter final String stateString;
    private @Getter final Distance distance;

    ElevatorStates(Distance distance) {
        this.distance = distance;
        this.stateString = this.name();
    }

    ElevatorStates() {
        this.distance = null;
        this.stateString = this.name();
    }
}
