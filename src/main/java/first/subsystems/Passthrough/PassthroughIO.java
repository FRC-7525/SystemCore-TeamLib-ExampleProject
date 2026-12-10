package first.subsystems.Passthrough;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.Voltage;

public interface PassthroughIO {
    @AutoLog
    class PassthroughIOInputs {
        public boolean motorConnected = false;
        public double appliedVoltageVolts = 0.0;
    }

    default void updateInputs(PassthroughIOInputsAutoLogged inputs, double dt) {}

    default void setVoltage(Voltage voltage) {}
}