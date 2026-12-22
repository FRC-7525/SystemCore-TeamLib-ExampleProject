package first.opmodes;

import first.Robot;

import org.team7525.subsystem.opmodes.OpModeContext;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

@Teleop(name = "Competition", group = "Default")
public class CompetitionTeleop extends PeriodicOpMode {
    public CompetitionTeleop(Robot robot) {
        OpModeContext.setActiveScope(OpModeContext.Scope.COMPETITION);
    }

    @Override
    public void end() {
        OpModeContext.setActiveScope(OpModeContext.Scope.NONE);
    }

    @Override
    public void close() {
        end();
    }
}
