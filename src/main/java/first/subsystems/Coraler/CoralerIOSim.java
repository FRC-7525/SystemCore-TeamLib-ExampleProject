package first.subsystems.Coraler;

import static org.wpilib.units.Units.Volts;

public class CoralerIOSim implements CoralerIO {
    private double commandedVoltage = 0.0;
    private boolean beamBreakDetected = false;

    @Override
    public void updateInputs(CoralerIOInputsAutoLogged inputs, double dt) {
        inputs.beamBreakDetected = beamBreakDetected;
        inputs.motorConnected = true;
        inputs.appliedVoltageVolts = commandedVoltage;
    }

    @Override
    public void setVoltage(org.wpilib.units.measure.Voltage voltage) {
        commandedVoltage = voltage.in(Volts);
    }

    public void setBeamBreakDetected(boolean detected) {
        beamBreakDetected = detected;
    }
}