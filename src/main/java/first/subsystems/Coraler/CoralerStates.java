package first.subsystems.Coraler;

import org.team7525.subsystem.SubsystemStates;
import org.wpilib.units.measure.Voltage;
import first.subsystems.Coraler.CoralerConstants.OutputVoltageConfiguration;
import lombok.Getter;

public enum CoralerStates implements SubsystemStates {
    IDLE(OutputVoltageConfiguration.IDLE_VOLTAGE),
    INTAKING(OutputVoltageConfiguration.INTAKING_VOLTAGE),
    OUTTAKING(OutputVoltageConfiguration.OUTTAKING_VOLTAGE),
    HOLDING(OutputVoltageConfiguration.HOLDING_VOLTAGE),
    VOLTAGE_OVERRIDE(OutputVoltageConfiguration.IDLE_VOLTAGE);

    private @Getter final Voltage voltage;
    private @Getter final String stateString;

    private CoralerStates(Voltage voltage) {
        this.voltage = voltage;
        this.stateString = this.name();
    }
}
