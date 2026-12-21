package first.robot.util;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Seconds;

import org.junit.jupiter.api.Test;

class ElapsedTimerTest {
  private org.wpilib.units.measure.Time now = Seconds.zero();
  private final TimeSource clock = () -> now;

  @Test
  void measuresFromResetPoint() {
    ElapsedTimer timer = new ElapsedTimer(clock);
    assertFalse(timer.hasElapsed(Seconds.of(1.0)));

    now = Seconds.of(0.5);
    assertFalse(timer.hasElapsed(Seconds.of(1.0)));
    assertTrue(timer.hasElapsed(Seconds.of(0.5)));

    now = Seconds.of(2.0);
    timer.reset();
    assertFalse(timer.hasElapsed(Seconds.of(1.0)));
    now = Seconds.of(3.0);
    assertTrue(timer.hasElapsed(Seconds.of(1.0)));
  }
}
