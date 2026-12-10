package first.subsystems.Passthrough;

import org.team7525.subsystem.SubsystemStates;
import org.wpilib.units.measure.Voltage;

public enum PassthroughStates implements SubsystemStates {
    IDLE(PassthroughConstants.VoltageConfiguration.IDLE_VOLTAGE),
    INTAKING(PassthroughConstants.VoltageConfiguration.INTAKING_VOLTAGE);

    private final String stateString;
    private final Voltage voltage;

    PassthroughStates(Voltage voltage) {
        this.voltage = voltage;
        this.stateString = this.name();
    }

    public Voltage getVoltage() {
        return this.voltage;
    }

    @Override
    public String getStateString() {
        return this.stateString;
    }
}