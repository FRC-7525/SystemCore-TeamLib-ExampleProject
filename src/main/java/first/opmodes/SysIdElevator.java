package first.opmodes;

import first.Robot;
import first.GlobalConstants.Tuning;

import org.team7525.subsystem.opmodes.OpModeContext;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;

@Utility(name = "SysId Elevator", group = "SysId")
public class SysIdElevator extends PeriodicOpMode {
    public SysIdElevator(Robot robot) {
        OpModeContext.setActiveScope(OpModeContext.Scope.SYSID);
        Tuning.setSysIdElevator(true);
    }

    @Override public void end() { Tuning.setSysIdElevator(false); OpModeContext.setActiveScope(OpModeContext.Scope.NONE); }
    @Override public void close() { end(); }
}
