package first.subsystems.Elevator;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Volts;
import org.littletonrobotics.junction.Logger;
import org.team7525.simpleSim.SimpleElevatorSim;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import static org.team7525.util.Zeros.*;
import static first.subsystems.Elevator.ElevatorConstants.SUBSYSTEM_NAME;
import static first.subsystems.Elevator.ElevatorConstants.MechanicalConfiguration.*;
import static first.subsystems.Elevator.ElevatorConstants.SimulationConfiguration.*;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.sim.TalonFXSimState;

public class ElevatorIOSim extends ElevatorIOReal {
    private TalonFXSimState elevatorMotorSimState = new TalonFXSimState(elevatorMotor);
    private TalonFXSimState elevatorFollowerMotorSimState = new TalonFXSimState(elevatorFollowerMotor);
    private SimpleElevatorSim elevatorSim;

    private Notifier simNotifier = null;
    private double lastSimTime = ZERO_DOUBLE;

    public ElevatorIOSim() {
        super();
        elevatorSim = new SimpleElevatorSim(
            GEARBOX, // Motors
            GEAR_RATIO,
            CARRIAGE_MASS,
            DRUM_RADIUS,
            MIN_HEIGHT,
            MAX_HEIGHT,
            STARTING_HEIGHT,
            SIMULATE_GRAVITY,
            AXIS_OF_MOVEMENT,
            RIGGING_TYPE,
            STAGES
        );
        startSimThread();
    }

    @Override
    public void updateInputs(ElevatorIOInputsAutoLogged inputs, double dt) {
        inputs.primaryMotorData = new ElevatorIOData(
            true,
            elevatorSim.getCurrentHeight().in(Meters),
            elevatorSim.getCurrentVelocity().in(MetersPerSecond),
            elevatorMotorSimState.getMotorVoltageMeasure().in(Volts),
            elevatorMotorSimState.getSupplyCurrentMeasure().in(Amps),
            elevatorMotorSimState.getTorqueCurrentMeasure().in(Amps),
            ZERO_DOUBLE
        );
        inputs.followerMotorData = new ElevatorIOData(
            true,
            elevatorSim.getCurrentHeight().in(Meters),
            elevatorSim.getCurrentVelocity().in(MetersPerSecond),
            elevatorFollowerMotorSimState.getMotorVoltageMeasure().in(Volts),
            elevatorFollowerMotorSimState.getSupplyCurrentMeasure().in(Amps),
            elevatorFollowerMotorSimState.getTorqueCurrentMeasure().in(Amps),
            ZERO_DOUBLE
        );
        deviceAlerts.report();
    }

    @Override
    public void logSimulation() {
        Logger.recordOutput(SUBSYSTEM_NAME + "/Mechanism2d", elevatorSim.getMechanism2d());
        var poses = elevatorSim.getStagePoses();
        for (int index = 0; index < poses.size(); index++) {
            Logger.recordOutput(SUBSYSTEM_NAME + "/Pose" + index, poses.get(index));
        }
    }

    private void startSimThread() {
        elevatorMotor.getSimState().Orientation = CHASSIS_REFERENCE;
        elevatorMotor.getSimState().setMotorType(MOTOR_TYPE);
        elevatorFollowerMotor.getSimState().Orientation = CHASSIS_REFERENCE;
        elevatorFollowerMotor.getSimState().setMotorType(MOTOR_TYPE);

        lastSimTime = Utils.getCurrentTimeSeconds();

        /* Run simulation at a faster rate so PID gains behave more reasonably */
        simNotifier = new Notifier(() -> {
            /* Calculate the time delta */
            final double currentTime = Utils.getCurrentTimeSeconds();
            final double deltaTime = currentTime - lastSimTime;
            lastSimTime = currentTime;

            /* First set the supply voltage of all the devices */
            elevatorMotorSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
            elevatorFollowerMotorSimState.setSupplyVoltage(RobotController.getBatteryVoltage());

            /* Then calculate the new position and velocity of the simulated elevator */
            elevatorSim.update(deltaTime, elevatorMotorSimState.getMotorVoltageMeasure());

            /* Apply the new rotor position and velocity to the motors (before gear ratio) */
            elevatorSim.syncMotors(elevatorMotorSimState);
            elevatorSim.syncMotors(elevatorFollowerMotorSimState);
        });
        simNotifier.startPeriodic(SIMULATION_LOOP_PERIOD);
    }
}
