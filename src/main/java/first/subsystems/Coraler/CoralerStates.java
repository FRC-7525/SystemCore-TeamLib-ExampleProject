package first.subsystems.Coraler;

import org.team7525.subsystem.SubsystemStates;
import org.wpilib.units.measure.Voltage;

public enum CoralerStates implements SubsystemStates {
    IDLE(CoralerConstants.VoltageConfiguration.IDLE_VOLTAGE),
    INTAKING(CoralerConstants.VoltageConfiguration.INTAKING_VOLTAGE),
    OUTTAKING(CoralerConstants.VoltageConfiguration.OUTTAKING_VOLTAGE),
    HOLDING(CoralerConstants.VoltageConfiguration.HOLDING_VOLTAGE);

    private final Voltage voltage;
    private final String stateString;

    private CoralerStates(Voltage voltage) {
        this.voltage = voltage;
        this.stateString = this.name();
    }

    @Override
    public String getStateString() {
        return stateString;
    }

    public Voltage getVoltage() {
        return voltage;
    }
}
