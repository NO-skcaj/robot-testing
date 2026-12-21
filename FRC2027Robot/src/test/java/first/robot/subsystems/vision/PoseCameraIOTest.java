package first.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Seconds;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class PoseCameraIOTest {
  @Test
  void storesAndLoadsMeasurements() {
    PoseCameraIOInputs inputs = new PoseCameraIOInputs();
    Pose2d pose = new Pose2d(Meters.of(2.0), Meters.of(3.0), new Rotation2d(Degrees.of(45.0)));
    VisionConstants.StdDevs std =
        new VisionConstants.StdDevs(Meters.of(0.3), Meters.of(0.4), Radians.of(0.5));
    List<PoseCameraIO.VisionData> data =
        List.of(new PoseCameraIO.VisionData(pose, Seconds.of(1.25), std, new int[] {7, 12}));

    PoseCameraIO.storeMeasurements(inputs, data);
    List<PoseCameraIO.VisionData> loaded = PoseCameraIO.loadMeasurements(inputs);

    assertEquals(1, loaded.size());
    assertEquals(1.25, loaded.get(0).timestamp().in(Seconds), 1e-9);
    assertEquals(2.0, loaded.get(0).pose().getMeasureX().in(Meters), 1e-9);
    assertEquals(0.3, loaded.get(0).stdDevs().x().in(Meters), 1e-9);
    assertEquals(2, loaded.get(0).targetIds().length);
    assertEquals(7, loaded.get(0).targetIds()[0]);
    assertEquals(12, loaded.get(0).targetIds()[1]);
  }

  @Test
  void handlesEmptyMeasurements() {
    PoseCameraIOInputs inputs = new PoseCameraIOInputs();
    PoseCameraIO.storeMeasurements(inputs, List.of());
    assertTrue(PoseCameraIO.loadMeasurements(inputs).isEmpty());
  }
}
