package first;

import first.subsystems.Coraler.Coraler;
import first.subsystems.Drive.Drive;
import first.subsystems.Elevator.Elevator;
import first.subsystems.Manager.Manager;
import first.subsystems.Passthrough.Passthrough;
import first.subsystems.Vision.Vision;

public class Supersystem {
    private static final Passthrough passthrough = Passthrough.getInstance();
    private static final Elevator elevator = Elevator.getInstance();
    private static final Drive drive = Drive.getInstance();
    private static final Coraler coraler = Coraler.getInstance();
    private static final Manager manager = Manager.getInstance();
    private static final Vision vision = Vision.getInstance();


    private static Supersystem instance;

    public static Supersystem getInstance() {
        if (instance == null) {
            instance = new Supersystem();
        }
        return instance;
    }

    private Supersystem() {
        // ANY INIT LOGIC GOES HERE
    }

    public void periodic() {
        elevator.periodic();
        drive.periodic();
        coraler.periodic();
        passthrough.periodic();
        manager.periodic();
        vision.periodic();
    }

    public void afterPeriodic() {
        elevator.afterPeriodic();
        drive.afterPeriodic();
        coraler.afterPeriodic();
        passthrough.afterPeriodic();
        manager.afterPeriodic();
    }

    public Elevator getElevator() {
        return elevator;
    }

    public Drive getDrive() {
        return drive;
    }

    public Coraler getCoraler() {
        return coraler;
    }

    public Passthrough getIntake() {
        return passthrough;
    }

    public Manager getManager() {
        return manager;
    }

    public Vision getVision() {
        return vision;
    }

}
