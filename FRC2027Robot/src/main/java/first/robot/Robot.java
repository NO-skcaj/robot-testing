// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import java.util.Date;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;

public class Robot extends LoggedOpModeRobot {
  private final RobotContainer container;

  public Robot() {
    // Record metadata
    Logger.recordMetadata("ProjectName", "FRC2027Robot");
    Logger.recordMetadata("TeamNumber", "3824");
    Logger.recordMetadata("BuildDate", new Date().toString());

    // Set up data receivers and replay source
    switch (Constants.currentMode) {
      case REAL:
        // Running on a real robot, log to a USB stick and NetworkTables
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case SIM:
        // Running a physics simulator, log to NetworkTables
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case REPLAY:
        // Replaying a log, set up the replay source
        setUseTiming(false);
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
    }

    // Start AdvantageKit logger
    Logger.start();

    container = new RobotContainer();
  }

  public RobotContainer getContainer() {
    return container;
  }

  @Override
  public void robotPeriodic() {
    container.updateInputs();
    Scheduler.getDefault().run();
    container.applyOutputs();
  }

  @Override
  public void simulationPeriodic() {
    container.simulationPeriodic();
  }

  @Override
  public void close() {
    container.close();
    super.close();
  }
}
