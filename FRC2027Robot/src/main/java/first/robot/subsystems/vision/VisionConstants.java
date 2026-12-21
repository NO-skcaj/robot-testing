// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.vision;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Seconds;

import first.robot.subsystems.vision.VisionConfig.CameraType;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

/** Constants for PhotonVision and Limelight AprilTag localization. */
public final class VisionConstants {
  public static final Field FIELD = Fields.DEFAULT_FIELD.loadField();

  public static final Transform3d ROBOT_TO_PHOTON_CAMERA =
      new Transform3d(
          new Translation3d(Meters.of(0.30), Meters.of(0.0), Meters.of(0.50)),
          new Rotation3d(Radians.zero(), Degrees.of(-20.0), Radians.zero()));

  /** Identity means the Limelight keeps its own configured camera pose. */
  public static final Transform3d ROBOT_TO_LIMELIGHT = new Transform3d();

  /**
   * To add or remove a camera, edit only this list. Each entry selects the
   * hardware IO class for REAL mode and creates matching sim and replay IOs.
   */
  public static final VisionConfig[] CAMERAS = {
    new VisionConfig("photonCamera", CameraType.PHOTON, ROBOT_TO_PHOTON_CAMERA),
    new VisionConfig("limelight", CameraType.LIMELIGHT, ROBOT_TO_LIMELIGHT),
  };

  /** Measurement trust values for x, y, and heading. */
  public record StdDevs(Distance x, Distance y, Angle heading) {}

  public static final StdDevs PHOTON_MULTI_TAG_STD_DEVS =
      new StdDevs(Meters.of(0.3), Meters.of(0.3), Radians.of(0.6));
  public static final StdDevs PHOTON_SINGLE_TAG_STD_DEVS =
      new StdDevs(Meters.of(1.0), Meters.of(1.0), Radians.of(2.0));
  public static final StdDevs LIMELIGHT_DEFAULT_STD_DEVS =
      new StdDevs(Meters.of(0.5), Meters.of(0.5), Radians.of(1.0));

  // Vision measurement validation limits.
  public static final Time MAX_MEASUREMENT_AGE = Seconds.of(0.75);
  public static final Time MAX_FUTURE_SKEW = Seconds.of(0.25);
  public static final Distance MAX_POSE_JUMP = Meters.of(2.5);
  public static final Distance MIN_STD_DEV_METERS = Meters.of(0.001);
  public static final Distance MAX_STD_DEV_METERS = Meters.of(10.0);
  public static final Angle MIN_STD_DEV_HEADING = Radians.of(0.001);
  public static final Angle MAX_STD_DEV_HEADING = Radians.of(10.0);
  public static final int MAX_TAG_ID = 64;
  public static final int MAX_FRAMES_PER_UPDATE = 4;

  private VisionConstants() {}
}
