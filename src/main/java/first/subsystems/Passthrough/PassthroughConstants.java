package first.subsystems.Passthrough;

import static org.wpilib.units.Units.Volts;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Voltage;

import com.ctre.phoenix6.CANBus;

public final class PassthroughConstants {
    public static final String SUBSYSTEM_NAME = "Passthrough";

    public static final class ElectricalConfiguration {
        public static final int MOTOR_CAN_ID = 33;
        public static final CANBus CAN_BUS = new CANBus(CANPort.CAN_S0);
    }

    public static final class VoltageConfiguration {
        public static final Voltage INTAKING_VOLTAGE = Volts.of(6.0);
        public static final Voltage IDLE_VOLTAGE = Volts.of(0.0);
    }

    private PassthroughConstants() {}
}