// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.vision;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform3d;

/** AdvantageKit auto-logged inputs for one pose camera. */
@AutoLog
public class PoseCameraIOInputs {
  public String name = "";
  public Transform3d offset = new Transform3d();
  public boolean connected = false;

  public Pose2d[] measurementPoses = new Pose2d[0];
  public double[] measurementTimestampsSeconds = new double[0];
  public double[] measurementStdDevXMeters = new double[0];
  public double[] measurementStdDevYMeters = new double[0];
  public double[] measurementStdDevHeadingRadians = new double[0];
  public int[][] measurementTargetIds = new int[0][];

  public int[] lastSeenTagIds = new int[0];
}
