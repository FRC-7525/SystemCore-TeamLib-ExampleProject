package first.opmodes;

import first.Robot;
import first.GlobalConstants.Tuning;

import org.team7525.subsystem.opmodes.OpModeContext;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;

@Utility(name = "SysId All", group = "SysId")
public class SysIdAll extends PeriodicOpMode {
    public SysIdAll(Robot robot) {
        OpModeContext.setActiveScope(OpModeContext.Scope.SYSID);
        Tuning.setSysIdDrive(true);
        Tuning.setSysIdElevator(true);
    }

    @Override
    public void end() {
        Tuning.setSysIdDrive(false);
        Tuning.setSysIdElevator(false);
        OpModeContext.setActiveScope(OpModeContext.Scope.NONE);
    }

    @Override
    public void close() {
        end();
    }
}
