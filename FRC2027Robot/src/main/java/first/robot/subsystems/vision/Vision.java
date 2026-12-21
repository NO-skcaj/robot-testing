// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.vision;

import first.robot.Constants;
import first.robot.subsystems.swerve.SwerveSubsystem;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Time;

/** Runs all pose cameras, logs their inputs, and sends pose estimates to swerve. */
public class Vision {
  private final SwerveSubsystem swerve;
  private final PoseCameraIO[] cameraIOs;
  private final PoseCameraIOInputsAutoLogged[] cameraInputs;
  private final String[] cameraNames;
  private final int[] acceptedCounts;
  private final int[] rejectedCounts;

  public Vision(SwerveSubsystem swerve) {
    this.swerve = swerve;

    VisionConfig[] configs = VisionConstants.CAMERAS;
    cameraIOs = new PoseCameraIO[configs.length];
    cameraInputs = new PoseCameraIOInputsAutoLogged[configs.length];
    cameraNames = new String[configs.length];
    acceptedCounts = new int[configs.length];
    rejectedCounts = new int[configs.length];

    for (int i = 0; i < configs.length; i++) {
      cameraNames[i] = configs[i].name();
      try {
        cameraIOs[i] = createCameraIO(configs[i], swerve);
      } catch (RuntimeException e) {
        cameraIOs[i] = new PoseCameraIO() {};
        Logger.recordOutput("Vision/" + cameraNames[i] + "/InitError", e.toString());
      }
      cameraInputs[i] = new PoseCameraIOInputsAutoLogged();
    }
  }

  private static PoseCameraIO createCameraIO(VisionConfig config, SwerveSubsystem swerve) {
    return switch (Constants.currentMode) {
      case REAL ->
          switch (config.type()) {
            case PHOTON -> new PoseCameraIOPhoton(config);
            case LIMELIGHT ->
                new PoseCameraIOLimelight(config, swerve::getHeading);
          };
      case SIM -> new PoseCameraIOSim(config);
      case REPLAY -> new PoseCameraIOReplay(config);
    };
  }

  public void periodic() {
    if (Constants.currentMode == Constants.Mode.SIM) {
      PoseCameraIOSim.updateRobotPose(swerve.getPose());
    }

    Time now = RobotController.getMeasureMonotonicTime();
    for (int i = 0; i < cameraIOs.length; i++) {
      try {
        cameraIOs[i].updateInputs(cameraInputs[i]);
      } catch (RuntimeException e) {
        cameraInputs[i].connected = false;
        PoseCameraIO.storeMeasurements(cameraInputs[i], List.of());
        Logger.recordOutput("Vision/" + cameraNames[i] + "/UpdateError", e.toString());
      }
      Logger.processInputs("Vision/" + cameraNames[i], cameraInputs[i]);

      int accepted = 0;
      int rejected = 0;
      String lastReject = "NONE";
      if (cameraInputs[i].connected) {
        Pose2d currentPose = swerve.getPose();
        for (PoseCameraIO.VisionData data :
            PoseCameraIO.loadMeasurements(cameraInputs[i])) {
          VisionValidator.Result result = VisionValidator.validate(data, currentPose, now);
          if (result.accepted()) {
            swerve.addVisionMeasurement(
                data.pose(),
                data.timestamp(),
                data.stdDevs().x(),
                data.stdDevs().y(),
                data.stdDevs().heading());
            accepted++;
          } else {
            rejected++;
            lastReject = result.reason().name();
          }
        }
      }
      acceptedCounts[i] += accepted;
      rejectedCounts[i] += rejected;
      Logger.recordOutput("Vision/" + cameraNames[i] + "/Accepted", accepted);
      Logger.recordOutput("Vision/" + cameraNames[i] + "/Rejected", rejected);
      Logger.recordOutput("Vision/" + cameraNames[i] + "/TotalAccepted", acceptedCounts[i]);
      Logger.recordOutput("Vision/" + cameraNames[i] + "/TotalRejected", rejectedCounts[i]);
      Logger.recordOutput("Vision/" + cameraNames[i] + "/LastReject", lastReject);
    }
  }

  public boolean isHealthy() {
    for (int i = 0; i < cameraInputs.length; i++) {
      if (!cameraInputs[i].connected) {
        return false;
      }
    }
    return true;
  }
}
