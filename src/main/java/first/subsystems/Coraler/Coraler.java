package first.subsystems.Coraler;

import static first.GlobalConstants.ROBOT_MODE;
import static first.subsystems.Coraler.CoralerConstants.SUBSYSTEM_NAME;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team7525.subsystem.ManagedSubsystem;
import org.team7525.subsystem.annotations.StateAction;
import org.team7525.controlConstants.LoggedTunableNumber;
import static org.wpilib.units.Units.Volts;
import first.GlobalConstants.RobotMode;
import first.GlobalConstants.Tuning;

/**
 * Coral mechanism state machine.
 * Each normal state maps to a fixed voltage; VOLTAGE_OVERRIDE is only active through tuning controls.
 */
public class Coraler extends ManagedSubsystem<CoralerStates> {
    private static Coraler instance;
    private final CoralerIO io;
    private final CoralerIOInputsAutoLogged inputs = new CoralerIOInputsAutoLogged();
    private final LoggedTunableNumber voltageOverrideVolts = new LoggedTunableNumber(SUBSYSTEM_NAME + "/Tuning/VoltageOverrideVolts", true, 0.0);

    private Coraler(CoralerIO io) {
        super(SUBSYSTEM_NAME, CoralerStates.IDLE);
        this.io = io;
    }

    public static Coraler getInstance() {
        if (instance == null) {
            instance = switch (ROBOT_MODE) {
                case RobotMode.REAL -> new Coraler(new CoralerIOReal());
                case RobotMode.SIM -> new Coraler(new CoralerIOSim());
                case RobotMode.REPLAY -> new Coraler(new CoralerIO() {});
            };
        }
        return instance;
    }

    @Override
    public void periodic() {
        super.periodic();
        io.updateInputs(inputs);
        Logger.processInputs(SUBSYSTEM_NAME, inputs);
    }

    @Override
    protected void runDefaultState() {
        Logger.recordOutput(SUBSYSTEM_NAME + "/VoltageOverrideActive", false);
        io.setVoltage(getState().getVoltage());
    }

    @StateAction("VOLTAGE_OVERRIDE")
    private void runVoltageOverride() {
        if (!Tuning.coralerEnabled()) {
            io.setVoltage(CoralerStates.IDLE.getVoltage());
            setState(CoralerStates.IDLE);
            return;
        }
        double requestedVolts = Math.max(-12.0, Math.min(12.0, voltageOverrideVolts.get()));
        Logger.recordOutput(SUBSYSTEM_NAME + "/VoltageOverrideActive", true);
        Logger.recordOutput(SUBSYSTEM_NAME + "/Tuning/RequestedVoltageVolts", requestedVolts);
        io.setVoltage(Volts.of(requestedVolts));
    }

    @Override
    protected void stateExit() {
        if (getState() == CoralerStates.VOLTAGE_OVERRIDE) {
            io.setVoltage(Volts.of(0.0));
        }
    }

    public void setSimulatedBeamBreakDetected(boolean detected) {
        if (io instanceof CoralerIOSim simIO) {
            simIO.setBeamBreakDetected(detected);
        }
    }

    @AutoLogOutput(key = SUBSYSTEM_NAME+"/BeamBreakDetected")
    public boolean isBeamBreakDetected() {
        return inputs.beamBreakDetected;
    }

    /** Returns the most recently sampled motor output voltage for diagnostics and simulation tests. */
    public double getAppliedVoltageVolts() {
        return inputs.appliedVoltageVolts;
    }
}
