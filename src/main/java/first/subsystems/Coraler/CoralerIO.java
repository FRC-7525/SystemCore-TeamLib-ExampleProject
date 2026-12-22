package first.subsystems.Coraler;

import org.littletonrobotics.junction.AutoLog;
import org.team7525.util.Zeros;
import org.wpilib.units.measure.Voltage;

public interface CoralerIO {
    @AutoLog
    public static class CoralerIOInputs {
        public boolean beamBreakDetected = false;
        public boolean motorConnected = false;
        public double appliedVoltageVolts = Zeros.ZERO_DOUBLE;
    }

    default void updateInputs(CoralerIOInputsAutoLogged inputs) {}

    default void setVoltage(Voltage voltage) {}
}