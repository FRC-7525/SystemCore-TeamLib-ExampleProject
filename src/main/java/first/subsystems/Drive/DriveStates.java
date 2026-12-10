package first.subsystems.Drive;

import org.team7525.subsystem.SubsystemStates;

public enum DriveStates implements SubsystemStates{
    DISABLED(() -> Drive.getInstance().stop()),
    MANUAL_OPEN_LOOP_FIELD(() -> {Drive.getInstance().runFieldRelativeOpenLoopManual();}),
    MANUAL_OPEN_LOOP_ROBOT(() -> {Drive.getInstance().runRobotRelativeOpenLoopManual();}),
    AUTONOMOUS(() -> {/* DO NOTHING */}),
    AUTO_ALIGN(() -> {/* DO NOTHING */}),
    PRECISION_MANUAL_OPEN_LOOP_FIELD(() -> {Drive.getInstance().runPrecisionManual();}),
    SNAKE_DRIVE_MANUAL(() -> {Drive.getInstance().runSnakeDriveManual();});

    private final String stateString;
    private final Runnable runnable;

    private DriveStates(Runnable runnable) {
        this.stateString = this.name();
        this.runnable = runnable;
    }

    @Override
    public String getStateString() {
        return stateString;
    }

    public void runState() {
        runnable.run();
    }
}
