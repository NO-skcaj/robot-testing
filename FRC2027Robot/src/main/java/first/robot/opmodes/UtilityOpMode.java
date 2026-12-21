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
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.StateMachine;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;
import org.wpilib.units.measure.Time;

/** Utility opmode that tests arm/elevator presets and outtake using a StateMachine. */
@Utility(name = "Utility - Mechanism Preset Test", group = "Utility")
public class UtilityOpMode implements OpMode {
  private static final Time MOVE_TIMEOUT = Seconds.of(3.0);
  private static final Time OUTTAKE_TIME = Seconds.of(1.0);

  private final RobotContainer container;
  private final Superstructure superstructure;
  private final IntakeSubsystem intake;
  private final SwerveSubsystem swerve;
  private StateMachine testStateMachine;

  public UtilityOpMode(Robot robot) {
    container = robot.getContainer();
    superstructure = container.getSuperstructure();
    intake = container.getIntake();
    swerve = container.getSwerve();
  }

  private StateMachine buildTestStateMachine() {
    StateMachine machine = new StateMachine("Utility Mechanism Preset State Machine");

    Command stow = superstructure.moveToCommand(Preset.STOW);
    Command intakePosition = superstructure.moveToCommand(Preset.INTAKE);
    Command score = superstructure.moveToCommand(Preset.SCORE);
    Command outtake = intake.outtakeCommand();
    Command stop =
        Command.parallel(
                superstructure.holdCommand(), intake.stopCommand(), swerve.stopCommand())
            .named("Utility Stop");

    ElapsedTimer stateTimer = new ElapsedTimer();

    StateMachine.State stowState = machine.addState(stow);
    StateMachine.State intakeState = machine.addState(intakePosition);
    StateMachine.State scoreState = machine.addState(score);
    StateMachine.State outtakeState = machine.addState(outtake);
    StateMachine.State finish = machine.addState(stop);

    machine.setInitialState(stowState);
    stowState.onEnter(stateTimer::reset);
    intakeState.onEnter(stateTimer::reset);
    scoreState.onEnter(stateTimer::reset);
    outtakeState.onEnter(stateTimer::reset);

    stowState
        .switchTo(intakeState)
        .when(() -> superstructure.isAtRequestedPreset() || stateTimer.hasElapsed(MOVE_TIMEOUT));
    intakeState
        .switchTo(scoreState)
        .when(() -> superstructure.isAtRequestedPreset() || stateTimer.hasElapsed(MOVE_TIMEOUT));
    scoreState
        .switchTo(outtakeState)
        .when(() -> superstructure.isAtRequestedPreset() || stateTimer.hasElapsed(MOVE_TIMEOUT));
    outtakeState.switchTo(finish).when(() -> stateTimer.hasElapsed(OUTTAKE_TIME));

    return machine;
  }

  @Override
  public void start() {
    container.stopAll();
    testStateMachine = buildTestStateMachine();
    Scheduler.getDefault().schedule(testStateMachine);
  }

  @Override
  public void end() {
    cancelTest();
    container.stopAll();
  }

  @Override
  public void close() {
    cancelTest();
    container.stopAll();
  }

  private void cancelTest() {
    if (testStateMachine != null) {
      Scheduler.getDefault().cancel(testStateMachine);
      testStateMachine = null;
    }
  }
}
