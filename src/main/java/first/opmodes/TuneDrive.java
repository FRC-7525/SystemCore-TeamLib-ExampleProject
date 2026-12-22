package first.opmodes;

import first.Robot;
import first.GlobalConstants.Tuning;

import org.team7525.subsystem.opmodes.OpModeContext;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;

@Utility(name = "Tune Drive", group = "Tuning")
public class TuneDrive extends PeriodicOpMode {
    public TuneDrive(Robot robot) {
        OpModeContext.setActiveScope(OpModeContext.Scope.TUNING);
        Tuning.setDrive(true);
    }

    @Override public void end() { Tuning.setDrive(false); OpModeContext.setActiveScope(OpModeContext.Scope.NONE); }
    @Override public void close() { end(); }
}
