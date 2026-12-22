package first.subsystems.Elevator;

import static first.GlobalConstants.LOOP_PERIOD;
import static first.subsystems.Elevator.ElevatorConstants.MechanicalConfiguration.ROTATION_TO_LINEAR_VELOCITY_CONVERSION;
import static first.subsystems.Elevator.ElevatorConstants.MechanicalConfiguration.MIN_HEIGHT;
import static first.subsystems.Elevator.ElevatorConstants.MechanicalConfiguration.MAX_HEIGHT;
import static first.subsystems.Elevator.ElevatorConstants.SetpointConfiguration.SETPOINT_TOLERANCE;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Volts;
import java.util.function.BooleanSupplier;
import static first.subsystems.Elevator.ElevatorConstants.SUBSYSTEM_NAME;
import org.littletonrobotics.junction.Logger;
import static first.subsystems.Elevator.ElevatorConstants.ControlsConfiguration.*;

import org.team7525.controlConstants.LoggedTunableNumber;
import org.team7525.subsystem.ManagedSubsystem;
import org.team7525.subsystem.annotations.StateAction;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Distance;

import com.ctre.phoenix6.SignalLogger;
import static org.team7525.util.Zeros.*;
import static first.GlobalConstants.ROBOT_MODE;
import static first.GlobalConstants.Tuning;
import first.GlobalConstants.RobotMode;
import first.subsystems.Elevator.ElevatorConstants.ControlsConfiguration;

/**
 * Elevator position controller and mechanism state machine.
 * Normal states issue a target position; test states directly issue SysId or override voltages.
 */
public class Elevator extends ManagedSubsystem<ElevatorStates> {
    private static Elevator instance;
    private final ElevatorIO io;
    private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
    
    // Zeroing and hard stop detection
    private boolean isZeroed = false;
    private final Debouncer hardStopDebouncer = new Debouncer(ControlsConfiguration.DEBOUNCE_TIME, Debouncer.DebounceType.RISING);
    private final BooleanSupplier isHardStopped;

    private final LoggedTunableNumber setpointOverrideMeters = new LoggedTunableNumber(SUBSYSTEM_NAME + "/Tuning/SetpointOverrideMeters", true, 0.0);
    private final Timer sysIdTimer = new Timer();
    private boolean sysIdRunning = false;
    private boolean activeSysIdDynamic;
    private boolean activeSysIdForward;
    private boolean sysIdTimedOut;

    public static Elevator getInstance() {
        if (instance == null) {
            instance = switch (ROBOT_MODE) {
                case RobotMode.REAL -> new Elevator(new ElevatorIOReal());
                case RobotMode.SIM -> new Elevator(new ElevatorIOSim());
                case RobotMode.REPLAY -> new Elevator(new ElevatorIO() {});
                default -> throw new IllegalStateException("Unexpected value: " + ROBOT_MODE);
            };
        }
        return instance;
    }

    private Elevator(ElevatorIO io) {
        super(SUBSYSTEM_NAME, ElevatorStates.IDLE);
        this.io = io;

        this.isHardStopped = () -> {
            return hardStopDebouncer.calculate(
                Math.abs(inputs.primaryMotorData.velocityMetersPerSec()) < HARD_STOPPED_VELOCITY_THRESHOLD.timesConversionFactor(ROTATION_TO_LINEAR_VELOCITY_CONVERSION).in(MetersPerSecond)
                && inputs.primaryMotorData.torqueCurrentAmps() > HARD_STOPPED_CURRENT_THRESHOLD.in(Amps)
            );
        };
    }

    @Override
    public void periodic() {
        super.periodic();
        io.updateInputs(inputs, LOOP_PERIOD);
        Logger.processInputs(SUBSYSTEM_NAME, inputs);
        if (Tuning.elevatorEnabled() && (PID_CONSTANTS.hasChanged() || FF_CONSTANTS.hasChanged())) {
            io.setPIDAndFF(
                PID_CONSTANTS.getKP(),
                PID_CONSTANTS.getKI(),
                PID_CONSTANTS.getKD(),
                FF_CONSTANTS.getKS(),
                FF_CONSTANTS.getKV(),
                FF_CONSTANTS.getKA(),
                FF_CONSTANTS.getKG()
            );
        }
        if (Tuning.elevatorEnabled() && MOTION_MAGIC_CONSTANTS.hasChanged()) {
            io.setMotionMagic(
                MOTION_MAGIC_CONSTANTS.getKCruiseVelocity(),
                MOTION_MAGIC_CONSTANTS.getKMaxAcceleration(),
                MOTION_MAGIC_CONSTANTS.getKJerk()
            );
        }
        io.logSimulation();
        Logger.recordOutput(SUBSYSTEM_NAME + "/ZeroPosition", isZeroed);
    }

    @Override
    protected void runDefaultState() {
        stopSysIdOutputIfNeeded();
        runPositionState(getRequestedPosition(), "Position");
        isZeroed = false;
    }

    @StateAction("SETPOINT_OVERRIDE")
    private void runSetpointOverride() {
        if (!Tuning.elevatorEnabled()) {
            io.stop();
            setState(ElevatorStates.IDLE);
            return;
        }
        stopSysIdOutputIfNeeded();
        runPositionState(getRequestedPosition(), "SetpointOverride");
        isZeroed = false;
    }

    private void runPositionState(Distance requestedPosition, String mode) {
        Logger.recordOutput(SUBSYSTEM_NAME + "/Outputs/RequestedPositionMeters", requestedPosition.in(Meters));
        Logger.recordOutput(SUBSYSTEM_NAME + "/Outputs/Mode", mode);
        io.runPosition(requestedPosition, ZERO_VOLTAGE);
    }

    @StateAction("ZEROING")
    private void zero() {
        stopSysIdOutputIfNeeded();
        if (isZeroed) {
            return; // Already zeroed (shouldn't happen, but just in case)
        } else if (isHardStopped.getAsBoolean()) {
            // Reached 0
            isZeroed = true;
            io.zero();
            return;
        }
        io.calibrateZero();
    }

    @StateAction("MANUAL_CONTROL")
    private void manualControl() {
        stopSysIdOutputIfNeeded();
        // runPosition(Manager.getInstance().accessManualInputs())
    }

    @StateAction({
        "SYSID_QUASISTATIC_FORWARD",
        "SYSID_QUASISTATIC_REVERSE",
        "SYSID_DYNAMIC_FORWARD",
        "SYSID_DYNAMIC_REVERSE"
    })
    private void runSysIdState() {
        boolean dynamic = getState() == ElevatorStates.SYSID_DYNAMIC_FORWARD
            || getState() == ElevatorStates.SYSID_DYNAMIC_REVERSE;
        boolean forward = getState() == ElevatorStates.SYSID_QUASISTATIC_FORWARD
            || getState() == ElevatorStates.SYSID_DYNAMIC_FORWARD;

        if (sysIdTimedOut && activeSysIdDynamic == dynamic && activeSysIdForward == forward) return;
        if (!sysIdRunning || activeSysIdDynamic != dynamic || activeSysIdForward != forward) {
            sysIdRunning = true;
            sysIdTimedOut = false;
            activeSysIdDynamic = dynamic;
            activeSysIdForward = forward;
            sysIdTimer.restart();
            SignalLogger.writeString("state", (activeSysIdDynamic ? "dynamic" : "quasistatic") + (activeSysIdForward ? "-forward" : "-reverse"));
        }

        if (sysIdTimer.hasElapsed(ControlsConfiguration.SysIDConstants.TIMEOUT_SECONDS)) {
            sysIdTimedOut = true;
            stopSysIdOutputIfNeeded();
            return;
        }

        double magnitude = activeSysIdDynamic
            ? ControlsConfiguration.SysIDConstants.STEP_VOLTS
            : Math.min(ControlsConfiguration.SysIDConstants.STEP_VOLTS, sysIdTimer.get() * ControlsConfiguration.SysIDConstants.RAMP_RATE_VOLTS_PER_SECOND);
        double requestedVolts = (activeSysIdForward ? 1.0 : -1.0) * magnitude;
        Logger.recordOutput(SUBSYSTEM_NAME + "/Mode", "SysId");
        Logger.recordOutput(SUBSYSTEM_NAME + "/SysIdRequestedVoltageVolts", requestedVolts);
        Logger.recordOutput(SUBSYSTEM_NAME + "/SysId/PositionMeters", inputs.primaryMotorData.positionMeters());
        Logger.recordOutput(SUBSYSTEM_NAME + "/SysId/VelocityMetersPerSecond", inputs.primaryMotorData.velocityMetersPerSec());
        Logger.recordOutput(SUBSYSTEM_NAME + "/SysId/AppliedVoltageVolts", inputs.primaryMotorData.appliedVoltageVolts());
        io.runVoltage(Volts.of(requestedVolts));
    }

    @Override
    protected void stateExit() {
        if (getState().name().startsWith("SYSID_")) {
            stopSysIdOutputIfNeeded();
            sysIdTimedOut = false;
        } else if (getState() == ElevatorStates.SETPOINT_OVERRIDE) {
            io.stop();
        }
    }

    private void stopSysIdOutputIfNeeded() {
        if (sysIdRunning) {
            io.stop();
            sysIdRunning = false;
            sysIdTimer.stop();
            SignalLogger.writeString("state", "none");
        }
    }

    public boolean isAtSetpoint() {
        if (getState().getDistance() == null && getState() != ElevatorStates.SETPOINT_OVERRIDE) return false;
        double positionErrorMeters = Math.abs(
            inputs.primaryMotorData.positionMeters() - getRequestedPosition().in(Meters)
        );
        return positionErrorMeters <= SETPOINT_TOLERANCE.in(Meters);
    }

    /** Most recently sampled elevator position, in meters. */
    public double getPositionMeters() {
        return inputs.primaryMotorData.positionMeters();
    }

    /** Most recently sampled elevator velocity, in meters per second. */
    public double getVelocityMetersPerSecond() {
        return inputs.primaryMotorData.velocityMetersPerSec();
    }

    /** Most recently sampled primary motor output voltage. */
    public double getAppliedVoltageVolts() {
        return inputs.primaryMotorData.appliedVoltageVolts();
    }

    /** Current commanded target, in meters; null for states without a position target. */
    public Double getRequestedPositionMeters() {
        Distance requestedPosition = getRequestedPosition();
        return requestedPosition == null ? null : requestedPosition.in(Meters);
    }

    private Distance getRequestedPosition() {
        if (getState() == ElevatorStates.SETPOINT_OVERRIDE) {
            if (!Tuning.elevatorEnabled()) return MIN_HEIGHT;
            double boundedMeters = Math.max(
                MIN_HEIGHT.in(Meters),
                Math.min(MAX_HEIGHT.in(Meters), setpointOverrideMeters.get())
            );
            return Meters.of(boundedMeters);
        }
        return getState().getDistance();
    }
}
