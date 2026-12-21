// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmodes;

import first.robot.Robot;
import first.robot.RobotContainer;
import first.robot.autonomous.AutoPaths;
import org.wpilib.command3.Command;
import org.wpilib.opmode.Autonomous;

/** Autonomous opmode that follows a BLine JSON path, then scores. */
@Autonomous(name = "Auto - BLine JSON Path", group = "Auto")
public class AutonomousOpMode extends BLineAutoOpMode {
  public AutonomousOpMode(Robot robot) {
    super(robot);
  }

  @Override
  protected Command createPathCommand(RobotContainer container) {
    return container
        .getPathFollower()
        .tryFollowJsonPath(AutoPaths.JSON_STRAIGHT_PATH)
        .orElse(null);
  }
}
