package first.subsystems.Passthrough;

import static first.subsystems.Passthrough.PassthroughConstants.ElectricalConfiguration.*;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

public class PassthroughIOReal implements PassthroughIO {
    private final TalonFX motor = new TalonFX(MOTOR_CAN_ID, CAN_BUS);
    private final VoltageOut voltageRequest = new VoltageOut(0.0);

    @Override
    public void updateInputs(PassthroughIOInputsAutoLogged inputs, double dt) {
        inputs.motorConnected = motor.isConnected();
        inputs.appliedVoltageVolts = motor.getMotorVoltage().getValue().in(Volts);
    }

    @Override
    public void setVoltage(org.wpilib.units.measure.Voltage voltage) {
        motor.setControl(voltageRequest.withOutput(voltage.in(Volts)));
    }
}