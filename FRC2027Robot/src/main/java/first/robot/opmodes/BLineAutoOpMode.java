// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmodes;

import static org.wpilib.units.Units.Seconds;

import first.robot.Robot;
import first.robot.RobotContainer;
import first.robot.subsystems.Superstructure;
import first.robot.subsystems.SuperstructurePlanner.Preset;
import first.robot.subsystems.intake.IntakeSubsystem;
import first.robot.subsystems.swerve.SwerveSubsystem;
import first.robot.util.ElapsedTimer;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.StateMachine;
import org.wpilib.opmode.OpMode;
import org.wpilib.units.measure.Time;

/** Shared autonomous routine: follow a BLine path, score, then stop. */
public abstract class BLineAutoOpMode implements OpMode {
  private static final Time PATH_TIMEOUT = Seconds.of(12.0);
  private static final Time SCORE_TIMEOUT = Seconds.of(3.0);
  private static final Time OUTTAKE_TIME = Seconds.of(1.0);

  private final RobotContainer container;
  private final Superstructure superstructure;
  private final IntakeSubsystem intake;
  private final SwerveSubsystem swerve;
  private StateMachine autoStateMachine;

  protected BLineAutoOpMode(Robot robot) {
    container = robot.getContainer();
    superstructure = container.getSuperstructure();
    intake = container.getIntake();
    swerve = container.getSwerve();
  }

  protected abstract Command createPathCommand(RobotContainer container);

  private StateMachine buildAutoStateMachine(Command pathCommand) {
    StateMachine machine = new StateMachine("Auto BLine and Score State Machine");

    Command scorePosition = superstructure.moveToCommand(Preset.SCORE);
    Command outtake = intake.outtakeCommand();
    Command stop =
        Command.parallel(
                superstructure.holdCommand(), intake.stopCommand(), swerve.stopCommand())
            .named("Auto Stop");

    ElapsedTimer stateTimer = new ElapsedTimer();

    StateMachine.State pathState = machine.addState(pathCommand);
    StateMachine.State scoreState = machine.addState(scorePosition);
    StateMachine.State outtakeState = machine.addState(outtake);
    StateMachine.State finishState = machine.addState(stop);
    machine.setInitialState(pathState);

    pathState.onEnter(stateTimer::reset);
    scoreState.onEnter(stateTimer::reset);
    outtakeState.onEnter(stateTimer::reset);

    pathState.switchTo(scoreState).whenComplete();
    pathState.switchTo(finishState).when(() -> stateTimer.hasElapsed(PATH_TIMEOUT));
    scoreState.switchTo(outtakeState).when(superstructure::isAtRequestedPreset);
    scoreState.switchTo(finishState).when(() -> stateTimer.hasElapsed(SCORE_TIMEOUT));
    outtakeState.switchTo(finishState).when(() -> stateTimer.hasElapsed(OUTTAKE_TIME));

    return machine;
  }

  @Override
  public void start() {
    container.stopAll();
    autoStateMachine = null;
    Command pathCommand;
    try {
      pathCommand = createPathCommand(container);
    } catch (RuntimeException e) {
      Logger.recordOutput("Auto/PathError", e.toString());
      return;
    }
    if (pathCommand == null) {
      Logger.recordOutput("Auto/PathError", "Path could not be loaded");
      return;
    }
    autoStateMachine = buildAutoStateMachine(pathCommand);
    Scheduler.getDefault().schedule(autoStateMachine);
  }

  @Override
  public void end() {
    cancelAuto();
    container.stopAll();
  }

  @Override
  public void close() {
    cancelAuto();
    container.stopAll();
  }

  private void cancelAuto() {
    if (autoStateMachine != null) {
      Scheduler.getDefault().cancel(autoStateMachine);
      autoStateMachine = null;
    }
  }
}
