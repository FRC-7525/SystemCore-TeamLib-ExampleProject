// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first;

import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.team7525.io.StatusSignalRefresher;

/**
 * The methods in this class are called automatically corresponding to each
 * mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the
 * package after creating
 * this project, you must also update the manifest file in the resource
 * directory.
 */
public class Robot extends LoggedRobot {
  private final Supersystem supersystem = Supersystem.getInstance();

  /** Called once at the beginning of the robot program. */
  public Robot() {
    Logger.addDataReceiver(new WPILOGWriter()); // Log to a USB stick ("/U/logs")
    Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
    Logger.start(); // Start logging! No more data receivers, replay sources, or metadata values may
                    // be added.
    StatusSignalRefresher.getInstance().finalizeStatusSignals();
  }

  /** This function is run once each time the robot enters autonomous mode. */
  @Override
  public void autonomousInit() {
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {

  }

  /**
   * This function is called once each time the robot enters teleoperated mode.
   */
  @Override
  public void teleopInit() {
  }

  /** This function is called periodically during teleoperated mode. */
  @Override
  public void teleopPeriodic() {
  }

  /** This function is called once each time the robot enters utility mode. */
  @Override
  public void utilityInit() {
  }

  /** This function is called periodically during utility mode. */
  @Override
  public void utilityPeriodic() {
  }

  @Override
  public void robotPeriodic() {
    StatusSignalRefresher.getInstance().refreshStatusSignals();
    supersystem.periodic();
    supersystem.afterPeriodic();
    // if (controller.getL1Button()) {
    // SignalLogger.start();
    // }
    // if (controller.getR1Button()) {
    // SignalLogger.stop();
    // }
    // if (controller.getTriangleButton()) {
    // elevator.runSysId(false, true);
    // } else if (controller.getCircleButton()) {
    // elevator.runSysId(false, false);
    // } else if (controller.getSquareButton()) {
    // elevator.runSysId(true, true);
    // } else if (controller.getCrossButton()) {
    // elevator.runSysId(true, false);
    // } else {
    // elevator.stopSysId();
    // }
    // if (controller.getAButtonPressed()) {
    // elevator.setState(ElevatorStates.L1);
    // } else if (controller.getBButtonPressed()) {
    // elevator.setState(ElevatorStates.L2);
    // } else if (controller.getXButtonPressed()) {
    // elevator.setState(ElevatorStates.L3);
    // } else if (controller.getYButtonPressed()) {
    // elevator.setState(ElevatorStates.L4);
    // }
  }
}
