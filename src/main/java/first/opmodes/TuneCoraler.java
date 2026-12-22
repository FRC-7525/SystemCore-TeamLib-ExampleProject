package first.opmodes;

import first.Robot;
import first.GlobalConstants.Tuning;

import org.team7525.subsystem.opmodes.OpModeContext;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;

@Utility(name = "Tune Coraler", group = "Tuning")
public class TuneCoraler extends PeriodicOpMode {
    public TuneCoraler(Robot robot) {
        OpModeContext.setActiveScope(OpModeContext.Scope.TUNING);
        Tuning.setCoraler(true);
    }

    @Override
    public void end() {
        Tuning.setCoraler(false);
        OpModeContext.setActiveScope(OpModeContext.Scope.NONE);
    }

    @Override
    public void close() {
        end();
    }
}
