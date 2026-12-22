package first.subsystems.Coraler;

import static org.wpilib.units.Units.Volts;

import org.team7525.util.Zeros;
import org.wpilib.units.measure.Voltage;

public class CoralerIOSim implements CoralerIO {
    private double commandedVoltage = Zeros.ZERO_DOUBLE;
    private boolean beamBreakDetected = false;

    @Override
    public void updateInputs(CoralerIOInputsAutoLogged inputs) {
        inputs.beamBreakDetected = beamBreakDetected;
        inputs.motorConnected = true;
        inputs.appliedVoltageVolts = commandedVoltage;
    }

    @Override
    public void setVoltage(Voltage voltage) {
        commandedVoltage = voltage.in(Volts);
    }

    public void setBeamBreakDetected(boolean detected) {
        beamBreakDetected = detected;
    }
}