// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmodes;

import first.robot.Robot;
import first.robot.RobotContainer;
import first.robot.autonomous.AutoPaths;
import org.wpilib.command3.Command;
import org.wpilib.opmode.Autonomous;

/** Autonomous opmode that follows a BLine path built in Java code, then scores. */
@Autonomous(name = "Auto - BLine Code Path", group = "Auto")
public class ProgrammaticPathAutoOpMode extends BLineAutoOpMode {
  public ProgrammaticPathAutoOpMode(Robot robot) {
    super(robot);
  }

  @Override
  protected Command createPathCommand(RobotContainer container) {
    return container.getPathFollower().followPath(AutoPaths.curveAndTurn());
  }
}
