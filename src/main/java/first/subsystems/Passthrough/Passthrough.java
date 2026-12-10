package first.subsystems.Passthrough;

import static first.GlobalConstants.LOOP_PERIOD;

import org.littletonrobotics.junction.Logger;
import org.team7525.subsystem.ManagedSubsystem;

import first.GlobalConstants.RobotMode;
import static first.GlobalConstants.ROBOT_MODE;

public class Passthrough extends ManagedSubsystem<PassthroughStates> {
    private static Passthrough instance;
    private final PassthroughIO io;
    private final PassthroughIOInputsAutoLogged inputs = new PassthroughIOInputsAutoLogged();

    private Passthrough(PassthroughIO io) {
        super(PassthroughConstants.SUBSYSTEM_NAME, PassthroughStates.IDLE);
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
        io.updateInputs(inputs, LOOP_PERIOD);
        Logger.processInputs(PassthroughConstants.SUBSYSTEM_NAME, inputs);
        super.periodic();
    }

    @Override
    protected void runDefaultState() {
        io.setVoltage(getState().getVoltage());
    }
}