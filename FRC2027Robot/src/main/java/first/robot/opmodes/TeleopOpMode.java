// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmodes;

import static org.wpilib.units.Units.RadiansPerSecond;

import first.robot.Robot;
import first.robot.RobotContainer;
import first.robot.subsystems.Superstructure;
import first.robot.subsystems.intake.IntakeSubsystem;
import first.robot.subsystems.swerve.SwerveSubsystem;
import first.robot.subsystems.swerve.TunerConstants;
import first.robot.util.SafeMath;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.XboxController;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearVelocity;

/** Driver-controlled teleop opmode using Commands v3 for drive, superstructure, and intake. */
@Teleop(name = "Teleop - State Machine", group = "Driver")
public class TeleopOpMode implements OpMode {
  private final RobotContainer container;
  private final SwerveSubsystem swerve;
  private final Superstructure superstructure;
  private final IntakeSubsystem intake;
  private final CommandXboxController driver;
  private final XboxController pad;

  private Command driveCommand;
  private Command superstructureCommand;
  private StateMachine intakeStateMachine;

  public TeleopOpMode(Robot robot) {
    container = robot.getContainer();
    swerve = container.getSwerve();
    superstructure = container.getSuperstructure();
    intake = container.getIntake();
    driver = container.getDriver();
    pad = driver.getController();
  }

  private StateMachine buildIntakeStateMachine() {
    StateMachine machine = new StateMachine("Teleop Intake State Machine");

    StateMachine.State idle = machine.addState(intake.stopCommand());
    StateMachine.State runningIntake = machine.addState(intake.intakeCommand());
    StateMachine.State runningOuttake = machine.addState(intake.outtakeCommand());

    machine.setInitialState(idle);

    BooleanSupplier intakePressed =
        () -> pad.getLeftTrigger() > 0.5 && pad.getRightTrigger() <= 0.5;
    BooleanSupplier outtakePressed =
        () -> pad.getRightTrigger() > 0.5 && pad.getLeftTrigger() <= 0.5;

    idle.switchTo(runningIntake).when(intakePressed);
    idle.switchTo(runningOuttake).when(outtakePressed);
    runningIntake.switchTo(runningOuttake).when(outtakePressed);
    runningIntake.switchTo(idle).when(() -> !intakePressed.getAsBoolean());
    runningOuttake.switchTo(runningIntake).when(intakePressed);
    runningOuttake.switchTo(idle).when(() -> !outtakePressed.getAsBoolean());

    return machine;
  }

  @Override
  public void start() {
    container.stopAll();

    LinearVelocity maxSpeed = TunerConstants.kSpeedAt12Volts;
    AngularVelocity maxAngularRate = RadiansPerSecond.of(2.0 * Math.PI);
    driveCommand =
        swerve.driveFieldCentricCommand(
            () -> maxSpeed.times(SafeMath.applyDeadband(-pad.getLeftY())),
            () -> maxSpeed.times(SafeMath.applyDeadband(-pad.getLeftX())),
            () -> maxAngularRate.times(SafeMath.applyDeadband(-pad.getRightX())));
    swerve.setDefaultCommand(driveCommand);

    superstructureCommand =
        superstructure.teleopCommand(pad::getAButton, pad::getBButton, pad::getXButton);
    intakeStateMachine = buildIntakeStateMachine();

    Scheduler.getDefault().schedule(superstructureCommand);
    Scheduler.getDefault().schedule(intakeStateMachine);
  }

  @Override
  public void end() {
    cancelCommands();
    container.stopAll();
  }

  @Override
  public void close() {
    cancelCommands();
    container.stopAll();
  }

  private void cancelCommands() {
    if (superstructureCommand != null) {
      Scheduler.getDefault().cancel(superstructureCommand);
      superstructureCommand = null;
    }
    if (intakeStateMachine != null) {
      Scheduler.getDefault().cancel(intakeStateMachine);
      intakeStateMachine = null;
    }
  }
}
