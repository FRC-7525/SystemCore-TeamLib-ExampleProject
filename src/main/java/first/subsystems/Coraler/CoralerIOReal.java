package first.subsystems.Coraler;

import static first.subsystems.Coraler.CoralerConstants.ElectricalConfiguration.*;
import static org.wpilib.units.Units.Volts;

import org.wpilib.hardware.discrete.DigitalInput;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

public class CoralerIOReal implements CoralerIO {
    private final TalonFX motor = new TalonFX(MOTOR_CAN_ID, CAN_BUS);
    private final DigitalInput beamBreak = new DigitalInput(BEAM_BREAK_DIO_PORT);
    private final VoltageOut voltageRequest = new VoltageOut(0.0);

    @Override
    public void updateInputs(CoralerIOInputsAutoLogged inputs, double dt) {
        boolean rawBeamBreak = beamBreak.get();
        inputs.beamBreakDetected = BEAM_BREAK_ACTIVE_LOW ? !rawBeamBreak : rawBeamBreak;
        inputs.motorConnected = motor.isConnected();
        inputs.appliedVoltageVolts = motor.getMotorVoltage().getValue().in(Volts);
    }

    @Override
    public void setVoltage(org.wpilib.units.measure.Voltage voltage) {
        motor.setControl(voltageRequest.withOutput(voltage.in(Volts)));
    }
}