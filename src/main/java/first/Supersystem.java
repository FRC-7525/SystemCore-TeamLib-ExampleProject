package first;

import first.subsystems.Coraler.Coraler;
import first.subsystems.Drive.Drive;
import first.subsystems.Elevator.Elevator;
import first.subsystems.Manager.Manager;
import first.subsystems.Manager.TestControls;
import first.subsystems.Passthrough.Passthrough;
import first.subsystems.Vision.Vision;
import lombok.Getter;

/**
 * Owns the robot-wide subsystem update order.
 * Test-controls run first so a test state is already applied before normal subsystem code.
 */
public class Supersystem {
    private static @Getter final Passthrough passthrough = Passthrough.getInstance();
    private static @Getter final Elevator elevator = Elevator.getInstance();
    private static @Getter final Drive drive = Drive.getInstance();
    private static @Getter final Coraler coraler = Coraler.getInstance();
    private static @Getter final Manager manager = Manager.getInstance();
    private static @Getter final Vision vision = Vision.getInstance();


    private static Supersystem instance;

    public static Supersystem getInstance() {
        if (instance == null) {
            instance = new Supersystem();
        }
        return instance;
    }

    public void periodic() {
        // Test controls are selected before subsystems read their states.
        TestControls.getInstance().update();

        // Update sensor inputs and run each subsystem state action.
        elevator.periodic();
        drive.periodic();
        coraler.periodic();
        passthrough.periodic();
        manager.periodic();
        vision.periodic();

        // Send final actuator outputs after every state is known.
        elevator.afterPeriodic();
        drive.afterPeriodic();
        coraler.afterPeriodic();
        passthrough.afterPeriodic();
        manager.afterPeriodic();
    }
}
