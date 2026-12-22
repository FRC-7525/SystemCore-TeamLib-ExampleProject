package first.opmodes;

import first.Robot;
import first.GlobalConstants.Tuning;

import org.team7525.subsystem.opmodes.OpModeContext;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;

@Utility(name = "Tune All Subsystems", group = "Tuning")
public class TuneAll extends PeriodicOpMode {
    public TuneAll(Robot robot) {
        OpModeContext.setActiveScope(OpModeContext.Scope.TUNING);
        Tuning.setElevator(true);
        Tuning.setDrive(true);
        Tuning.setCoraler(true);
        Tuning.setPassthrough(true);
    }

    @Override
    public void end() {
        Tuning.setElevator(false);
        Tuning.setDrive(false);
        Tuning.setCoraler(false);
        Tuning.setPassthrough(false);
        OpModeContext.setActiveScope(OpModeContext.Scope.NONE);
    }

    @Override
    public void close() {
        end();
    }
}
