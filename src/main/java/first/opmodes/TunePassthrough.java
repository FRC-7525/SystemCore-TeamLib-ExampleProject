package first.opmodes;

import first.Robot;
import first.GlobalConstants.Tuning;

import org.team7525.subsystem.opmodes.OpModeContext;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;

@Utility(name = "Tune Passthrough", group = "Tuning")
public class TunePassthrough extends PeriodicOpMode {
    public TunePassthrough(Robot robot) {
        OpModeContext.setActiveScope(OpModeContext.Scope.TUNING);
        Tuning.setPassthrough(true);
    }

    @Override
    public void end() {
        Tuning.setPassthrough(false);
        OpModeContext.setActiveScope(OpModeContext.Scope.NONE);
    }

    @Override
    public void close() {
        end();
    }
}
