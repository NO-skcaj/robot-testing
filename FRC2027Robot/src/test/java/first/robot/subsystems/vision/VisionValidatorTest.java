package first.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Seconds;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Time;

class VisionValidatorTest {
  private static final VisionConstants.StdDevs GOOD_STD =
      new VisionConstants.StdDevs(Meters.of(0.3), Meters.of(0.3), Radians.of(0.5));
  private static final Time NOW = Seconds.of(10.0);

  private static Pose2d pose(double x, double y) {
    return new Pose2d(Meters.of(x), Meters.of(y), new Rotation2d(Degrees.zero()));
  }

  private static PoseCameraIO.VisionData data(
      Pose2d pose, Time timestamp, VisionConstants.StdDevs std, int[] tags) {
    return new PoseCameraIO.VisionData(pose, timestamp, std, tags);
  }

  @Test
  void acceptsReasonableMeasurement() {
    var result =
        VisionValidator.validate(
            data(pose(1.0, 1.0), Seconds.of(9.9), GOOD_STD, new int[] {7}),
            pose(1.1, 1.0),
            NOW);
    assertTrue(result.accepted());
  }

  @Test
  void rejectsOldAndFutureMeasurements() {
    assertEquals(
        VisionValidator.RejectReason.STALE_TIMESTAMP,
        VisionValidator.validate(
                data(pose(1.0, 1.0), Seconds.of(9.0), GOOD_STD, new int[] {7}),
                pose(0.0, 0.0),
                NOW)
            .reason());
    assertEquals(
        VisionValidator.RejectReason.FUTURE_TIMESTAMP,
        VisionValidator.validate(
                data(pose(1.0, 1.0), Seconds.of(10.5), GOOD_STD, new int[] {7}),
                pose(0.0, 0.0),
                NOW)
            .reason());
  }

  @Test
  void rejectsMissingOrBadTags() {
    assertEquals(
        VisionValidator.RejectReason.NO_TAGS,
        VisionValidator.validate(
                data(pose(1.0, 1.0), Seconds.of(9.9), GOOD_STD, new int[] {}),
                pose(0.0, 0.0),
                NOW)
            .reason());
    assertEquals(
        VisionValidator.RejectReason.BAD_TAG_ID,
        VisionValidator.validate(
                data(pose(1.0, 1.0), Seconds.of(9.9), GOOD_STD, new int[] {0}),
                pose(0.0, 0.0),
                NOW)
            .reason());
    assertEquals(
        VisionValidator.RejectReason.BAD_TAG_ID,
        VisionValidator.validate(
                data(pose(1.0, 1.0), Seconds.of(9.9), GOOD_STD, new int[] {65}),
                pose(0.0, 0.0),
                NOW)
            .reason());
  }

  @Test
  void rejectsBadStdDevs() {
    VisionConstants.StdDevs zeroStd =
        new VisionConstants.StdDevs(Meters.zero(), Meters.of(0.3), Radians.of(0.5));
    assertEquals(
        VisionValidator.RejectReason.BAD_STD_DEV,
        VisionValidator.validate(
                data(pose(1.0, 1.0), Seconds.of(9.9), zeroStd, new int[] {7}),
                pose(0.0, 0.0),
                NOW)
            .reason());
    VisionConstants.StdDevs nanStd =
        new VisionConstants.StdDevs(
            Meters.of(Double.NaN), Meters.of(0.3), Radians.of(0.5));
    assertEquals(
        VisionValidator.RejectReason.NON_FINITE_STD_DEV,
        VisionValidator.validate(
                data(pose(1.0, 1.0), Seconds.of(9.9), nanStd, new int[] {7}),
                pose(0.0, 0.0),
                NOW)
            .reason());
  }

  @Test
  void rejectsNonFiniteValuesAndNullData() {
    assertEquals(
        VisionValidator.RejectReason.NULL_DATA,
        VisionValidator.validate(null, pose(0.0, 0.0), NOW).reason());
    assertEquals(
        VisionValidator.RejectReason.NON_FINITE_TIMESTAMP,
        VisionValidator.validate(
                data(pose(1.0, 1.0), Seconds.of(Double.NaN), GOOD_STD, new int[] {7}),
                pose(0.0, 0.0),
                NOW)
            .reason());
    Pose2d nanPose =
        new Pose2d(
            Meters.of(1.0),
            Meters.of(1.0),
            new Rotation2d(Radians.of(Double.NaN)));
    assertEquals(
        VisionValidator.RejectReason.NON_FINITE_POSE,
        VisionValidator.validate(
                data(nanPose, Seconds.of(9.9), GOOD_STD, new int[] {7}),
                pose(0.0, 0.0),
                NOW)
            .reason());
  }

  @Test
  void rejectsLargeJumpUnlessPoseIsAtOrigin() {
    Pose2d current = pose(1.0, 1.0);
    assertEquals(
        VisionValidator.RejectReason.POSE_JUMP,
        VisionValidator.validate(
                data(pose(5.0, 1.0), Seconds.of(9.9), GOOD_STD, new int[] {7}),
                current,
                NOW)
            .reason());
    Pose2d origin = pose(0.0, 0.0);
    assertTrue(
        VisionValidator.validate(
                data(pose(5.0, 1.0), Seconds.of(9.9), GOOD_STD, new int[] {7}),
                origin,
                NOW)
            .accepted());
  }
}
