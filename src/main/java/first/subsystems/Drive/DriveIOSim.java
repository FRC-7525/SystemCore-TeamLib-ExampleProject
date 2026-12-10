package first.subsystems.Drive;

import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;

import com.ctre.phoenix6.Utils;

public class DriveIOSim extends DriveIOReal {
    private double lastSimTime;
    private Notifier simNotifier;

    public DriveIOSim() {
        startSimThread();
    }

    private void startSimThread() {
        lastSimTime = Utils.getCurrentTimeSeconds();

        simNotifier = new Notifier(() -> {
            double currentTime = Utils.getCurrentTimeSeconds();
            double dt = currentTime - lastSimTime;
            lastSimTime = currentTime;

            drivetrain.updateSimState(dt, RobotController.getBatteryVoltage());
        });
        simNotifier.startPeriodic(0.004); // 250 Hz
    }
}
