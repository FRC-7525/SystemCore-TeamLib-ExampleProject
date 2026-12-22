package first.subsystems.Passthrough;

import org.team7525.subsystem.SubsystemStates;
import org.wpilib.units.measure.Voltage;

import lombok.Getter;

public enum PassthroughStates implements SubsystemStates {
    IDLE(PassthroughConstants.VoltageConfiguration.IDLE_VOLTAGE),
    INTAKING(PassthroughConstants.VoltageConfiguration.INTAKING_VOLTAGE),
    VOLTAGE_OVERRIDE(PassthroughConstants.VoltageConfiguration.IDLE_VOLTAGE);

    private @Getter final String stateString;
    private @Getter final Voltage voltage;

    PassthroughStates(Voltage voltage) {
        this.voltage = voltage;
        this.stateString = this.name();
    }
}