// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.util;

import com.ctre.phoenix6.StatusCode;
import java.util.function.Supplier;

/** Helpers for CTRE configuration calls. */
public final class PhoenixStatus {
  private PhoenixStatus() {}

  /** Runs a configuration call and retries failed calls. Returns true when a call succeeds. */
  public static boolean applyWithRetry(Supplier<StatusCode> apply, int attempts) {
    if (apply == null) {
      return false;
    }
    int tries = Math.max(1, attempts);
    for (int i = 0; i < tries; i++) {
      try {
        StatusCode status = apply.get();
        if (status != null && status.isOK()) {
          return true;
        }
      } catch (RuntimeException ignored) {
        // Retry below.
      }
    }
    return false;
  }
}
