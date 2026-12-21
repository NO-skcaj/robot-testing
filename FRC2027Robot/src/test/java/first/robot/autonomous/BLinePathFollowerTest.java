package first.robot.autonomous;

import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import bline.path.Path;
import java.util.Optional;
import org.junit.jupiter.api.Test;

class BLinePathFollowerTest {
  @Test
  void loadsDeploySamplePath() {
    Optional<Path> path = BLinePathFollower.tryLoadJsonPath("sample-straight");
    assertTrue(path.isPresent());
    assertTrue(path.get().isValid());
  }

  @Test
  void invalidOrMissingPathsReturnEmpty() {
    assertTrue(BLinePathFollower.tryLoadJsonPath(null).isEmpty());
    assertTrue(BLinePathFollower.tryLoadJsonPath("").isEmpty());
    assertTrue(BLinePathFollower.tryLoadJsonPath("missing-path").isEmpty());
  }
}
