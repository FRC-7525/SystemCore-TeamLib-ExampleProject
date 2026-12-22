package first;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.team7525.subsystem.opmodes.OpModeContext;

import first.opmodes.CompetitionTeleop;
import first.opmodes.SysIdAll;
import first.opmodes.SysIdElevator;
import first.opmodes.TuneElevator;

/** Verifies that OpMode lifecycle hooks select and clear the correct robot scopes. */
class OpModeLifecycleTest {
    @BeforeEach
    void setup() {
        OpModeContext.setActiveScope(OpModeContext.Scope.NONE);
        GlobalConstants.Tuning.disableAll();
    }

    @AfterEach
    void teardown() {
        OpModeContext.setActiveScope(OpModeContext.Scope.NONE);
        GlobalConstants.Tuning.disableAll();
    }

    @Test
    void competitionModeIsTheOnlyScopeThatAllowsNormalTriggers() {
        CompetitionTeleop teleop = new CompetitionTeleop(null);

        assertEquals(OpModeContext.Scope.COMPETITION, OpModeContext.getActiveScope());
        assertTrue(OpModeContext.isActive(OpModeContext.Scope.COMPETITION));

        teleop.close();
        assertEquals(OpModeContext.Scope.NONE, OpModeContext.getActiveScope());
    }

    @Test
    void elevatorTuningModeEnablesOnlyElevatorTuning() {
        TuneElevator mode = new TuneElevator(null);

        assertEquals(OpModeContext.Scope.TUNING, OpModeContext.getActiveScope());
        assertTrue(GlobalConstants.Tuning.ELEVATOR);
        assertFalse(GlobalConstants.Tuning.DRIVE);
        assertFalse(GlobalConstants.Tuning.CORALER);
        assertFalse(GlobalConstants.Tuning.PASSTHROUGH);

        mode.close();
        assertFalse(GlobalConstants.Tuning.ELEVATOR);
    }

    @Test
    void elevatorSysIdModeDoesNotEnableDriveSysId() {
        SysIdElevator mode = new SysIdElevator(null);

        assertEquals(OpModeContext.Scope.SYSID, OpModeContext.getActiveScope());
        assertTrue(GlobalConstants.Tuning.SYSID_ELEVATOR);
        assertFalse(GlobalConstants.Tuning.SYSID_DRIVE);

        mode.close();
        assertFalse(GlobalConstants.Tuning.SYSID_ELEVATOR);
    }

    @Test
    void allSysIdModeEnablesBothCharacterizationFamilies() {
        SysIdAll mode = new SysIdAll(null);

        assertTrue(GlobalConstants.Tuning.SYSID_DRIVE);
        assertTrue(GlobalConstants.Tuning.SYSID_ELEVATOR);

        mode.close();
        assertFalse(GlobalConstants.Tuning.SYSID_DRIVE);
        assertFalse(GlobalConstants.Tuning.SYSID_ELEVATOR);
    }
}
