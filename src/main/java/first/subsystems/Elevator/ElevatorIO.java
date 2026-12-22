package first.subsystems.Elevator;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;

public interface ElevatorIO {
    @AutoLog
    public static class ElevatorIOInputs {
        public ElevatorIOData primaryMotorData = new ElevatorIOData();
        public ElevatorIOData followerMotorData = new ElevatorIOData();
    }

    record ElevatorIOData(
        boolean connected,
        double positionMeters,
        double velocityMetersPerSec,
        double appliedVoltageVolts,
        double supplyCurrentAmps,
        double torqueCurrentAmps,
        double temperatureCelsius
    ) {
        public ElevatorIOData() {
            this(
                false, 
                0.0, 
                0.0, 
                0.0, 
                0.0, 
                0.0, 
                0.0
            );
        }
    }

    default void updateInputs(ElevatorIOInputsAutoLogged inputs, double dt) {}

    // Simulation-only visualization hook; does not issue actuator commands.
    default void logSimulation() {}

    default void runVoltage(Voltage volts) {}

    default void stop() {}

    default void zero() {}

    default void calibrateZero() {}

    default void runPosition(Distance position, Voltage feedforward) {}

    default void setPIDAndFF(double kP, double kI, double kD, double kS, double kV, double kA, double kG) {}

    default void setMotionMagic(double cruiseVelocity, double acceleration, double jerk) {}

    default void setBrakeMode(boolean enabled) {}
}
    