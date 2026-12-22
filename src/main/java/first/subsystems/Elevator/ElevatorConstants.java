package first.subsystems.Elevator;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Kilograms;
import static first.GlobalConstants.BASE_CONFIG;

import org.team7525.controlConstants.FFConstants;
import org.team7525.controlConstants.MotionMagicConstants;
import org.team7525.controlConstants.PIDConstants;
import org.team7525.simpleSim.Axis;
import org.team7525.simpleSim.SimpleElevatorSim.RiggingType;
import org.team7525.util.GearRatio;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.LinearVelocityUnit;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.Per;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;

public final class ElevatorConstants {
    public static final String SUBSYSTEM_NAME = "Elevator";
    
    public static final class ElectricalConfiguration {
        public static final int LEADER_CAN_ID = 21;
        public static final int FOLLOWER_CAN_ID = 22;
        public static final CANBus CAN_BUS = new CANBus(CANPort.CAN_S0); // Both motors are on 1st systemcore bus
    }

    public static final class SetpointConfiguration {
        public static final Distance SETPOINT_TOLERANCE = Inches.of(1.0);
        //public static final Time SETTLING_TIME = Milliseconds.of(500);
        public static final Distance L1_HEIGHT = Meters.of(0.5);
        public static final Distance L2_HEIGHT = Meters.of(1.0);
        public static final Distance L3_HEIGHT = Meters.of(1.5);
        public static final Distance L4_HEIGHT = Meters.of(2.0);
    }

    public static final class MechanicalConfiguration {
        public static final DCMotor GEARBOX = DCMotor.getKrakenX60Foc(2);
        public static final Mass CARRIAGE_MASS = Kilograms.of(5);
        public static final GearRatio GEAR_RATIO = new GearRatio(11.0); // 11:1
        public static final Distance DRUM_RADIUS = Inches.of(1);
        public static final Per<DistanceUnit, AngleUnit> ROTATION_TO_LINEAR_CONVERSION = Meters.per(Rotations).ofNative(2 * Math.PI * DRUM_RADIUS.in(Meters) / GEAR_RATIO.getReduction());
        public static final Per<LinearVelocityUnit, AngularVelocityUnit> ROTATION_TO_LINEAR_VELOCITY_CONVERSION = MetersPerSecond.per(RotationsPerSecond).ofNative(ROTATION_TO_LINEAR_CONVERSION.in(Meters.per(Rotations)));
        public static final Distance MIN_HEIGHT = Meters.of(0.0);
        public static final Distance MAX_HEIGHT = Meters.of(5.0);
        public static final Distance STARTING_HEIGHT = Meters.of(0.0);
        public static final RiggingType RIGGING_TYPE = RiggingType.CASCADING;
        public static final int STAGES = 3;
    }
    
    public static final class ControlsConfiguration {
        // TODO: Tune and set production PID gains before operating the elevator on the robot.
        public static final PIDConstants PID_CONSTANTS = new PIDConstants(SUBSYSTEM_NAME, 0.0, 0.0, 0.0, true);
        public static final FFConstants FF_CONSTANTS = new FFConstants(SUBSYSTEM_NAME, 0.127, 0.065, 0.0, 0.079589, true);
        public static final double DEBOUNCE_TIME = 0.1; // seconds
        public static final MotionMagicConstants MOTION_MAGIC_CONSTANTS = new MotionMagicConstants(SUBSYSTEM_NAME, 11, 11, 0.0, 0.0, 0.0, true);
        public static final class SysIDConstants {
            public static final double RAMP_RATE_VOLTS_PER_SECOND = 1.0;
            public static final double STEP_VOLTS = 7.0;
            public static final double TIMEOUT_SECONDS = 10.0;
        }

        public static TalonFXConfiguration LEADER_CONFIG = BASE_CONFIG.clone()
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Brake)
            )
            .withFeedback(
                BASE_CONFIG.Feedback.clone()
                    // Software conversions use rotor rotations, so keep Phoenix's ratio at 1.
                    // TODO: Revisit if the sensor/conversion convention changes.
                    .withSensorToMechanismRatio(1.0)
            )
            .withSlot0(
                BASE_CONFIG.Slot0.clone()
                    .withKP(PID_CONSTANTS.getKP())
                    .withKI(PID_CONSTANTS.getKI())
                    .withKD(PID_CONSTANTS.getKD())
                    .withKS(FF_CONSTANTS.getKS())
                    .withKV(FF_CONSTANTS.getKV())
                    .withKA(FF_CONSTANTS.getKA())
                    .withKG(FF_CONSTANTS.getKG())
                    .withGravityType(GravityTypeValue.Elevator_Static)
            )
            .withMotionMagic(
                BASE_CONFIG.MotionMagic.clone()
                    .withMotionMagicCruiseVelocity(RotationsPerSecond.of(MOTION_MAGIC_CONSTANTS.getKCruiseVelocity()))
                    .withMotionMagicAcceleration(MOTION_MAGIC_CONSTANTS.getKMaxAcceleration())
                    .withMotionMagicJerk(MOTION_MAGIC_CONSTANTS.getKJerk())
            )
            .withSoftwareLimitSwitch(
                BASE_CONFIG.SoftwareLimitSwitch.clone()
                    .withReverseSoftLimitThreshold(Rotations.of(0))
                    .withReverseSoftLimitEnable(true)
            )
            .withClosedLoopGeneral(
                BASE_CONFIG.ClosedLoopGeneral.clone()
                    .withContinuousWrap(false)
            )
            .withCurrentLimits(
                BASE_CONFIG.CurrentLimits.clone()
                    .withSupplyCurrentLimit(Amps.of(40.0))
                    .withSupplyCurrentLimitEnable(true)
                    .withSupplyCurrentLowerLimit(Amps.of(0.0))
                    .withSupplyCurrentLowerTime(Seconds.of(1.5))
            );
        public static TalonFXConfiguration FOLLOWER_CONFIG = LEADER_CONFIG.clone();
        public static final AngularVelocity HARD_STOPPED_VELOCITY_THRESHOLD = RotationsPerSecond.of(1.0);
        public static final Current HARD_STOPPED_CURRENT_THRESHOLD = Amps.of(10);
    }

    public static final class SimulationConfiguration {
        public static final Time SIMULATION_LOOP_PERIOD = Milliseconds.of(2); // 2 ms or 500 Hz; 1000 Hz is 1 ms
        public static final boolean SIMULATE_GRAVITY = true;
        public static final Axis AXIS_OF_MOVEMENT = Axis.Z_AXIS;
        public static final MotorType MOTOR_TYPE = MotorType.KrakenX60;
        public static final ChassisReference CHASSIS_REFERENCE = ChassisReference.CounterClockwise_Positive;
    }
}
