package first.subsystems.Coraler;

import static first.GlobalConstants.LOOP_PERIOD;
import static first.GlobalConstants.ROBOT_MODE;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team7525.subsystem.ManagedSubsystem;
import first.GlobalConstants.RobotMode;

public class Coraler extends ManagedSubsystem<CoralerStates> {
    private static Coraler instance;
    private final CoralerIO io;
    private final CoralerIOInputsAutoLogged inputs = new CoralerIOInputsAutoLogged();

    private Coraler(CoralerIO io) {
        super(CoralerConstants.SUBSYSTEM_NAME, CoralerStates.IDLE);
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
        io.updateInputs(inputs, LOOP_PERIOD);
        Logger.processInputs(CoralerConstants.SUBSYSTEM_NAME, inputs);

        if (getState() != CoralerStates.OUTTAKING
                && getState() != CoralerStates.HOLDING
                && inputs.beamBreakDetected) {
            setState(CoralerStates.HOLDING);
        } else if (getState() == CoralerStates.HOLDING && !inputs.beamBreakDetected) {
            setState(CoralerStates.IDLE);
        }

        super.periodic();
    }

    @Override
    protected void runDefaultState() {
        io.setVoltage(getState().getVoltage());
    }

    public void setSimulatedBeamBreakDetected(boolean detected) {
        if (io instanceof CoralerIOSim simIO) {
            simIO.setBeamBreakDetected(detected);
        }
    }

    @AutoLogOutput(key = CoralerConstants.SUBSYSTEM_NAME + "BeamBreakDetected")
    public boolean isBeamBreakDetected() {
        return inputs.beamBreakDetected;
    }
}
