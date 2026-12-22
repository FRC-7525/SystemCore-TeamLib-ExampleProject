package first.subsystems.Coraler;

import static org.wpilib.units.Units.Volts;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Voltage;

import com.ctre.phoenix6.CANBus;

public final class CoralerConstants {
	public static final String SUBSYSTEM_NAME = "Coraler";

	public static final class ElectricalConfiguration {
		public static final int MOTOR_CAN_ID = 32;
		public static final CANBus CAN_BUS = new CANBus(CANPort.CAN_S0);
		public static final int BEAM_BREAK_DIO_PORT = 0;
		public static final boolean BEAM_BREAK_ACTIVE_LOW = true;
	}

	public static final class OutputVoltageConfiguration {
		public static final Voltage INTAKING_VOLTAGE = Volts.of(8.0);
		public static final Voltage OUTTAKING_VOLTAGE = Volts.of(-8.0);
		public static final Voltage HOLDING_VOLTAGE = Volts.of(1.0);
		public static final Voltage IDLE_VOLTAGE = Volts.of(0.0);
	}
}
