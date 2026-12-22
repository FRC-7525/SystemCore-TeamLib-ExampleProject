package first.subsystems.Drive;

import org.team7525.subsystem.SubsystemStates;

import lombok.Getter;

public enum DriveStates implements SubsystemStates{
    DISABLED,
    MANUAL_OPEN_LOOP_FIELD,
    MANUAL_OPEN_LOOP_ROBOT,
    AUTONOMOUS,
    AUTO_ALIGN,
    PRECISION_MANUAL_OPEN_LOOP_FIELD,
    SNAKE_DRIVE_MANUAL,
    SYSID_QUASISTATIC_FORWARD,
    SYSID_QUASISTATIC_REVERSE,
    SYSID_DYNAMIC_FORWARD,
    SYSID_DYNAMIC_REVERSE;

    private @Getter final String stateString;

    private DriveStates() {
        this.stateString = this.name();
    }
}
