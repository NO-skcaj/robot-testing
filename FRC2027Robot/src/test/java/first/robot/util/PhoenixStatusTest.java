package first.robot.util;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.StatusCode;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;

class PhoenixStatusTest {
  @Test
  void retriesUntilSuccess() {
    AtomicInteger calls = new AtomicInteger();
    boolean ok =
        PhoenixStatus.applyWithRetry(
            () -> {
              int call = calls.incrementAndGet();
              return call < 3 ? StatusCode.EcuIsNotPresent : StatusCode.OK;
            },
            3);
    assertTrue(ok);
    assertTrue(calls.get() == 3);
  }

  @Test
  void stopsAfterAttemptLimit() {
    AtomicInteger calls = new AtomicInteger();
    boolean ok =
        PhoenixStatus.applyWithRetry(
            () -> {
              calls.incrementAndGet();
              return StatusCode.EcuIsNotPresent;
            },
            2);
    assertFalse(ok);
    assertTrue(calls.get() == 2);
  }

  @Test
  void treatsExceptionsAsFailure() {
    assertFalse(
        PhoenixStatus.applyWithRetry(
            () -> {
              throw new IllegalStateException("device error");
            },
            2));
    assertFalse(PhoenixStatus.applyWithRetry(null, 2));
  }
}
