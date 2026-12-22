package first.subsystems.Passthrough;

import org.littletonrobotics.junction.AutoLog;
import org.team7525.util.Zeros;
import org.wpilib.units.measure.Voltage;

public interface PassthroughIO {
    @AutoLog
    class PassthroughIOInputs {
        public boolean motorConnected = false;
        public double appliedVoltageVolts = Zeros.ZERO_DOUBLE;
    }

    default void updateInputs(PassthroughIOInputsAutoLogged inputs) {}

    default void setVoltage(Voltage voltage) {}
}