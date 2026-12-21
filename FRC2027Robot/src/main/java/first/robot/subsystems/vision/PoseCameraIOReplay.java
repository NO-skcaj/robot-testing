// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.vision;

/** Replay implementation for a pose-estimating camera. */
public class PoseCameraIOReplay implements PoseCameraIO {
  private final VisionConfig config;

  public PoseCameraIOReplay(VisionConfig config) {
    this.config = config;
  }

  @Override
  public void updateInputs(PoseCameraIOInputs inputs) {
    inputs.name = config.name();
    inputs.offset = config.offset();
  }
}
