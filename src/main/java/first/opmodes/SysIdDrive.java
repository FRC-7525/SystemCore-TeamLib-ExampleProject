package first.opmodes;

import first.Robot;
import first.GlobalConstants.Tuning;

import org.team7525.subsystem.opmodes.OpModeContext;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;

@Utility(name = "SysId Drive", group = "SysId")
public class SysIdDrive extends PeriodicOpMode {
    public SysIdDrive(Robot robot) {
        OpModeContext.setActiveScope(OpModeContext.Scope.SYSID);
        Tuning.setSysIdDrive(true);
    }

    @Override
    public void end() {
        Tuning.setSysIdDrive(false);
        OpModeContext.setActiveScope(OpModeContext.Scope.NONE);
    }

    @Override
    public void close() {
        end();
    }
}
