package first.robot.util;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Seconds;

import org.junit.jupiter.api.Test;
import org.wpilib.units.measure.Time;

class SettledTimerTest {
  private Time now = Seconds.zero();
  private final TimeSource clock = () -> now;

  @Test
  void requiresConditionToStayTrueForDuration() {
    SettledTimer timer = new SettledTimer(clock);
    assertFalse(timer.update(true, Seconds.of(0.2)));

    now = Seconds.of(0.1);
    assertFalse(timer.update(true, Seconds.of(0.2)));

    now = Seconds.of(0.2);
    assertTrue(timer.update(true, Seconds.of(0.2)));
  }

  @Test
  void resetsWhenConditionBecomesFalse() {
    SettledTimer timer = new SettledTimer(clock);
    assertFalse(timer.update(true, Seconds.of(0.2)));
    now = Seconds.of(0.1);
    assertFalse(timer.update(false, Seconds.of(0.2)));
    now = Seconds.of(0.15);
    assertFalse(timer.update(true, Seconds.of(0.2)));
    now = Seconds.of(0.34);
    assertFalse(timer.update(true, Seconds.of(0.2)));
    now = Seconds.of(0.35);
    assertTrue(timer.update(true, Seconds.of(0.2)));
  }

  @Test
  void zeroDurationAcceptsImmediately() {
    SettledTimer timer = new SettledTimer(clock);
    assertTrue(timer.update(true, Seconds.zero()));
    assertFalse(timer.update(false, Seconds.zero()));
  }
}
