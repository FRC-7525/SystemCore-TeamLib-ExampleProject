package first.subsystems.Passthrough;

import static org.wpilib.units.Units.Volts;

public class PassthroughIOSim implements PassthroughIO {
    private double commandedVoltage = 0.0;

    @Override
    public void updateInputs(PassthroughIOInputsAutoLogged inputs, double dt) {
        inputs.motorConnected = true;
        inputs.appliedVoltageVolts = commandedVoltage;
    }

    @Override
    public void setVoltage(org.wpilib.units.measure.Voltage voltage) {
        commandedVoltage = voltage.in(Volts);
    }
}