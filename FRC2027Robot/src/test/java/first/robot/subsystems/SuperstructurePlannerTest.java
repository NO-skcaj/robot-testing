package first.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.subsystems.SuperstructurePlanner.Phase;
import first.robot.subsystems.SuperstructurePlanner.Preset;
import org.junit.jupiter.api.Test;

class SuperstructurePlannerTest {
  @Test
  void stagesRetractArmElevateSequence() {
    SuperstructurePlanner planner = new SuperstructurePlanner();
    assertEquals(Preset.HOLD, planner.requested());
    assertEquals(Phase.IDLE, planner.phase());
    assertFalse(planner.isAtRequestedPreset());

    planner.request(Preset.SCORE);
    assertEquals(Phase.RETRACT, planner.phase());

    planner.advance(false, true, false);
    assertEquals(Phase.RETRACT, planner.phase());

    planner.advance(true, false, false);
    assertEquals(Phase.ARM, planner.phase());

    planner.advance(true, false, true);
    assertEquals(Phase.ARM, planner.phase());

    planner.advance(true, true, false);
    assertEquals(Phase.ELEVATE, planner.phase());

    planner.advance(true, true, false);
    assertEquals(Phase.ELEVATE, planner.phase());

    planner.advance(true, true, true);
    assertEquals(Phase.SETTLED, planner.phase());
    assertTrue(planner.isAtRequestedPreset());
  }

  @Test
  void newRequestRestartsStaging() {
    SuperstructurePlanner planner = new SuperstructurePlanner();
    planner.request(Preset.INTAKE);
    planner.advance(true, true, true);
    planner.advance(true, true, true);
    planner.advance(true, true, true);
    assertTrue(planner.isAtRequestedPreset());

    planner.request(Preset.INTAKE);
    assertEquals(Phase.SETTLED, planner.phase());

    planner.request(Preset.STOW);
    assertEquals(Preset.STOW, planner.requested());
    assertEquals(Phase.RETRACT, planner.phase());
  }

  @Test
  void holdClearsRequestedPreset() {
    SuperstructurePlanner planner = new SuperstructurePlanner();
    planner.request(Preset.SCORE);
    planner.advance(true, true, true);
    planner.advance(true, true, true);
    planner.advance(true, true, true);
    planner.hold();
    assertEquals(Preset.HOLD, planner.requested());
    assertEquals(Phase.IDLE, planner.phase());
    assertFalse(planner.isAtRequestedPreset());
  }
}
