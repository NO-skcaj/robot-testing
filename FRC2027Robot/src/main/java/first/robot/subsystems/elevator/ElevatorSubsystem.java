// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.elevator;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;

import first.robot.Constants;
import first.robot.util.SafeMath;
import first.robot.util.SettledTimer;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.units.measure.Distance;

/** Elevator subsystem attached to the arm, with AdvantageKit IO logging. */
public class ElevatorSubsystem implements Mechanism {
  private final ElevatorIO io;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();

  private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Meters.of(1.0), Meters.of(1.0));
  private final LoggedMechanismLigament2d carriage;
  private final SettledTimer settledTimer = new SettledTimer();

  private Distance targetHeight = ElevatorConstants.START_HEIGHT;
  private boolean holdLatched = false;

  public ElevatorSubsystem() {
    io =
        switch (Constants.currentMode) {
          case REAL -> new ElevatorIOReal();
          case SIM -> new ElevatorIOSim();
          case REPLAY -> new ElevatorIO() {};
        };

    var root = mechanism.getRoot("Elevator", Meters.of(0.5), Meters.of(0.1));
    root.append(
        new LoggedMechanismLigament2d(
            "Rail", ElevatorConstants.MAX_HEIGHT, Degrees.of(90.0)));
    carriage =
        root.append(
            new LoggedMechanismLigament2d("Carriage", Meters.of(0.05), Degrees.of(90.0)));
  }

  /** Reads sensors and logs inputs. Call before commands run. */
  public void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator", inputs);
  }

  /** Writes the current target to hardware. Call after commands run. */
  public void applyOutputs() {
    boolean healthy = isHealthy();
    Logger.recordOutput("Elevator/Healthy", healthy);
    Logger.recordOutput("Elevator/Mechanism2d", mechanism);
    Logger.recordOutputMeasure("Elevator/TargetHeight", targetHeight);
    Logger.recordOutput("Elevator/AtTarget", isAtTarget());
    Logger.recordOutput("Elevator/Settled", isSettled());
    if (!healthy) {
      return;
    }

    io.setTargetHeight(targetHeight, ElevatorConstants.GRAVITY_FEEDFORWARD);
    carriage.setLength(inputs.height.plus(Meters.of(0.05)));
  }

  public void simulationPeriodic() {
    io.simulationPeriodic();
  }

  public Distance getHeight() {
    return inputs.height;
  }

  public Distance getTargetHeight() {
    return targetHeight;
  }

  public boolean isHealthy() {
    return inputs.connected
        && inputs.configurationOk
        && SafeMath.isFinite(inputs.height)
        && SafeMath.isFinite(inputs.velocity)
        && SafeMath.isFinite(targetHeight);
  }

  public boolean isAtTarget() {
    return isAtTarget(targetHeight);
  }

  public boolean isAtTarget(Distance target) {
    if (!isHealthy() || !SafeMath.isFinite(target)) {
      return false;
    }
    boolean positionOk =
        inputs.height.minus(target).abs(Meters)
            < ElevatorConstants.POSITION_TOLERANCE.in(Meters);
    boolean velocityOk =
        inputs.velocity.abs(MetersPerSecond)
            < ElevatorConstants.VELOCITY_TOLERANCE.in(MetersPerSecond);
    return positionOk && velocityOk;
  }

  /** Returns true after the elevator stays at its target for the settle time. */
  public boolean isSettled() {
    return settledTimer.update(isAtTarget(), ElevatorConstants.SETTLE_TIME);
  }

  public boolean isSettledAt(Distance target) {
    return settledTimer.update(isAtTarget(target), ElevatorConstants.SETTLE_TIME);
  }

  public void setTargetHeight(Distance height) {
    if (!SafeMath.isFinite(height)) {
      return;
    }
    Distance clamped = height;
    if (clamped.lt(ElevatorConstants.MIN_HEIGHT)) {
      clamped = ElevatorConstants.MIN_HEIGHT;
    }
    if (clamped.gt(ElevatorConstants.MAX_HEIGHT)) {
      clamped = ElevatorConstants.MAX_HEIGHT;
    }
    targetHeight = clamped;
    holdLatched = false;
  }

  /** Latches the current height once and holds it. */
  public void holdCurrentHeight() {
    if (!holdLatched && SafeMath.isFinite(inputs.height)) {
      setTargetHeight(inputs.height);
      holdLatched = true;
    }
  }

  public Command holdCurrentHeightCommand() {
    return runRepeatedly(this::holdCurrentHeight).named("Elevator Hold");
  }

  public Command goToHeightCommand(Distance height) {
    return runRepeatedly(() -> setTargetHeight(height))
        .named("Elevator Move To " + Math.round(height.in(Meters) * 1000) + " mm");
  }
}
