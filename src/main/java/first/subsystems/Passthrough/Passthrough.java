package first.subsystems.Passthrough;

import org.littletonrobotics.junction.Logger;
import org.team7525.subsystem.ManagedSubsystem;
import org.team7525.subsystem.annotations.StateAction;
import org.team7525.controlConstants.LoggedTunableNumber;
import static org.wpilib.units.Units.Volts;
import first.GlobalConstants.Tuning;

import first.GlobalConstants.RobotMode;
import static first.GlobalConstants.ROBOT_MODE;
import static first.subsystems.Passthrough.PassthroughConstants.SUBSYSTEM_NAME;

/**
 * Passthrough mechanism state machine.
 * It either runs a normal state voltage or a tuning override, never both at once.
 */
public class Passthrough extends ManagedSubsystem<PassthroughStates> {
    private static Passthrough instance;
    private final PassthroughIO io;
    private final PassthroughIOInputsAutoLogged inputs = new PassthroughIOInputsAutoLogged();
    private final LoggedTunableNumber voltageOverrideVolts = new LoggedTunableNumber(SUBSYSTEM_NAME + "/Tuning/VoltageOverrideVolts", true, 0.0);

    private Passthrough(PassthroughIO io) {
        super(SUBSYSTEM_NAME, PassthroughStates.IDLE);
        this.io = io;
    }

    public static Passthrough getInstance() {
        if (instance == null) {
            instance = switch (ROBOT_MODE) {
                case RobotMode.REAL -> new Passthrough(new PassthroughIOReal());
                case RobotMode.SIM -> new Passthrough(new PassthroughIOSim());
                case RobotMode.REPLAY -> new Passthrough(new PassthroughIO() {});
            };
        }
        return instance;
    }

    @Override
    public void periodic() {
        super.periodic();
        io.updateInputs(inputs);
        Logger.processInputs(PassthroughConstants.SUBSYSTEM_NAME, inputs);
    }

    @Override
    protected void runDefaultState() {
        Logger.recordOutput(SUBSYSTEM_NAME + "/Outputs/VoltageOverrideActive", false);
        io.setVoltage(getState().getVoltage());
    }

    @StateAction("VOLTAGE_OVERRIDE")
    private void runVoltageOverride() {
        if (!Tuning.passthroughEnabled()) {
            io.setVoltage(PassthroughStates.IDLE.getVoltage());
            setState(PassthroughStates.IDLE);
            return;
        }
        double requestedVolts = Math.max(-12.0, Math.min(12.0, voltageOverrideVolts.get()));
        Logger.recordOutput(SUBSYSTEM_NAME + "/Outputs/VoltageOverrideActive", true);
        Logger.recordOutput(SUBSYSTEM_NAME + "/Tuning/RequestedVoltageVolts", requestedVolts);
        io.setVoltage(Volts.of(requestedVolts));
    }

    @Override
    protected void stateExit() {
        if (getState() == PassthroughStates.VOLTAGE_OVERRIDE) {
            io.setVoltage(Volts.of(0.0));
        }
    }

    /** Returns the most recently sampled motor output voltage for diagnostics and simulation tests. */
    public double getAppliedVoltageVolts() {
        return inputs.appliedVoltageVolts;
    }
}