package first.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;

import org.junit.jupiter.api.Test;

class SafeMathTest {
  @Test
  void rejectsNonFiniteValues() {
    assertTrue(SafeMath.isFinite(1.0));
    assertFalse(SafeMath.isFinite(Double.NaN));
    assertFalse(SafeMath.isFinite(Double.POSITIVE_INFINITY));

    assertTrue(SafeMath.isFinite(Radians.zero()));
    assertFalse(SafeMath.isFinite(Radians.of(Double.NaN)));
    assertTrue(SafeMath.isFinite(Meters.of(2.0)));
    assertFalse(SafeMath.isFinite(Meters.of(Double.POSITIVE_INFINITY)));
    assertFalse(SafeMath.isFinite((org.wpilib.units.measure.Angle) null));
  }

  @Test
  void clampsAndUsesFallbackForNonFinite() {
    assertEquals(0.0, SafeMath.clamp(Double.NaN, -1.0, 1.0));
    assertEquals(-1.0, SafeMath.clamp(-5.0, -1.0, 1.0));
    assertEquals(1.0, SafeMath.clamp(5.0, -1.0, 1.0));
    assertEquals(0.25, SafeMath.clamp(0.25, -1.0, 1.0));
    assertEquals(0.5, SafeMath.clampFinite(Double.NaN, 0.0, 1.0, 0.5));
    assertEquals(1.0, SafeMath.clampFinite(2.0, 0.0, 1.0, 0.5));
  }

  @Test
  void shapesControllerInput() {
    assertEquals(0.0, SafeMath.applyDeadband(Double.NaN));
    assertEquals(0.0, SafeMath.applyDeadband(0.05, 0.08));
    assertEquals(0.0, SafeMath.applyDeadband(-0.05, 0.08));
    assertEquals(1.0, SafeMath.applyDeadband(1.0, 0.08));
    assertEquals(-1.0, SafeMath.applyDeadband(-1.0, 0.08));
    assertEquals(0.5, SafeMath.applyDeadband(0.54, 0.08), 1e-9);
  }
}
