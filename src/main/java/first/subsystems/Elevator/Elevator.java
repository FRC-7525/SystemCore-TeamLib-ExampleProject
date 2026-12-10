package first.subsystems.Elevator;

import static first.GlobalConstants.LOOP_PERIOD;
import static first.subsystems.Elevator.ElevatorConstants.MechanicalConfiguration.ROTATION_TO_LINEAR_VELOCITY_CONVERSION;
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

import com.ctre.phoenix6.SignalLogger;
import static org.team7525.util.Zeros.*;
import first.GlobalConstants;
import static first.GlobalConstants.ROBOT_MODE;
import first.GlobalConstants.RobotMode;

public class Elevator extends ManagedSubsystem<ElevatorStates> {
    private static Elevator instance;
    private final ElevatorIO io;
    private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
    
    // Zeroing and hard stop detection
    private boolean isZeroed = false;
    private final Debouncer hardStopDebouncer = new Debouncer(0.1, Debouncer.DebounceType.RISING);
    private final BooleanSupplier isHardStopped;

    private LoggedTunableNumber SetpointOverride = new LoggedTunableNumber(SUBSYSTEM_NAME + "/SetpointOverride", GlobalConstants.TUNE_MODE, 0.0);
    private static final double SYSID_RAMP_RATE_VOLTS_PER_SECOND = 1.0;
    private static final double SYSID_STEP_VOLTS = 7.0;
    private static final double SYSID_TIMEOUT_SECONDS = 10.0;
    private final Timer sysIdTimer = new Timer();
    private boolean sysIdRunning = false;
    private boolean sysIdDynamic;
    private boolean sysIdForward;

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
        if (PID_CONSTANTS.hasChanged() || FF_CONSTANTS.hasChanged()) {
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
        if (MOTION_MAGIC_CONSTANTS.hasChanged()) {
            io.setMotionMagic(
                MOTION_MAGIC_CONSTANTS.getKCruiseVelocity(),
                MOTION_MAGIC_CONSTANTS.getKMaxAcceleration(),
                MOTION_MAGIC_CONSTANTS.getKJerk()
            );
        }
        io.computeOutputs();
        Logger.recordOutput(SUBSYSTEM_NAME + "/ZeroPosition", isZeroed);
    }

    @Override
    protected void runDefaultState() {
        if (GlobalConstants.TUNE_MODE && SetpointOverride.getAsDouble() != 0.0) {
            io.runPosition(Meters.of(SetpointOverride.get()), ZERO_VOLTAGE);
        } else {
            io.runPosition(getState().getDistance(), ZERO_VOLTAGE);
        }
        isZeroed = false;
    }

    @StateAction("ZEROING")
    protected void zero() {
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
    protected void manualControl() {
        return;
        // runPosition(Manager.getInstance().accessManualInputs())
    }

    public void runSysId(boolean dynamic, boolean forward) {
        if (!sysIdRunning || sysIdDynamic != dynamic || sysIdForward != forward) {
            sysIdRunning = true;
            sysIdDynamic = dynamic;
            sysIdForward = forward;
            sysIdTimer.restart();
            SignalLogger.writeString("state", (dynamic ? "dynamic" : "quasistatic") + (forward ? "-forward" : "-reverse"));
        }

        if (sysIdTimer.hasElapsed(SYSID_TIMEOUT_SECONDS)) {
            stopSysId();
            return;
        }

        double magnitude = dynamic
            ? SYSID_STEP_VOLTS
            : Math.min(SYSID_STEP_VOLTS, sysIdTimer.get() * SYSID_RAMP_RATE_VOLTS_PER_SECOND);
        io.runVoltage(Volts.of((forward ? 1.0 : -1.0) * magnitude));
    }

    public void stopSysId() {
        if (sysIdRunning) {
            io.stop();
            sysIdRunning = false;
            sysIdTimer.stop();
            SignalLogger.writeString("state", "none");
        }
    }

    public boolean isAtSetpoint() {
        double positionErrorMeters = Math.abs(
            inputs.primaryMotorData.positionMeters() - getState().getDistance().in(Meters)
        );
        return positionErrorMeters <= SETPOINT_TOLERANCE.in(Meters);
    }
}
