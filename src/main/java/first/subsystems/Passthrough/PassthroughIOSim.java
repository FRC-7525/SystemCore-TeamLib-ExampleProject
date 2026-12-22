package first.subsystems.Passthrough;

import static org.wpilib.units.Units.Volts;

import org.team7525.util.Zeros;

public class PassthroughIOSim implements PassthroughIO {
    private double commandedVoltage = Zeros.ZERO_DOUBLE;

    @Override
    public void updateInputs(PassthroughIOInputsAutoLogged inputs) {
        inputs.motorConnected = true;
        inputs.appliedVoltageVolts = commandedVoltage;
    }

    @Override
    public void setVoltage(org.wpilib.units.measure.Voltage voltage) {
        commandedVoltage = voltage.in(Volts);
    }
}