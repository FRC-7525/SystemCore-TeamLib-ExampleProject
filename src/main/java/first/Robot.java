// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first;

import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.team7525.io.StatusSignalRefresher;
import first.subsystems.Manager.TestControls;

/**
 * The methods in this class are called automatically by the 2027 OpMode framework.
 * Hardware is shared across all opmodes through the singleton supersystem.
 */
public class Robot extends LoggedOpModeRobot {
    private final Supersystem supersystem = Supersystem.getInstance();

    public Robot() {
        Logger.addDataReceiver(new WPILOGWriter()); // Log to a USB stick ("/U/logs")
        Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
        Logger.start();                             // Start logging! No more data receivers, replay sources, or metadata values may
                                                    // be added.
        StatusSignalRefresher.getInstance().finalizeStatusSignals(); // Finalize the status signals to prevent any further modifications to the status signal list.
    }

    /*
     * This is the main 20 ms robot loop. StatusSignalRefresher makes sensor values
     * available before Supersystem asks each subsystem to update and run its state action.
     */
    @Override
    public void robotPeriodic() {
        // Refresh status signals before running the supersystem periodic method so that the latest values are available to subsystems.
        StatusSignalRefresher.getInstance().refreshStatusSignals();
        // Run the supersystem periodic method to update all subsystems and their inputs/states.
        // This also calls the afterPeriodic method of each subsystem to update their outputs based on their current states.
        supersystem.periodic();
    }

    @Override
    public void disabledInit() {
        // Test outputs must stop as soon as the robot is disabled.
        // The selected Utility OpMode may keep its tuning/SysId scope while disabled.
        TestControls.getInstance().emergencyStop();
    }
}
