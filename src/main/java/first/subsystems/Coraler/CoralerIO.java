package first.subsystems.Coraler;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.Voltage;

public interface CoralerIO {
    @AutoLog
    class CoralerIOInputs {
        public boolean beamBreakDetected = false;
        public boolean motorConnected = false;
        public double appliedVoltageVolts = 0.0;
    }

    default void updateInputs(CoralerIOInputsAutoLogged inputs, double dt) {}

    default void setVoltage(Voltage voltage) {}
}