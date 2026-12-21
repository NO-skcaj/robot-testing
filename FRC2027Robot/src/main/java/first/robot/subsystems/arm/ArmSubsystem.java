// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.arm;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import first.robot.Constants;
import first.robot.util.SafeMath;
import first.robot.util.SettledTimer;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;

/** 2025-style arm subsystem with AdvantageKit IO logging. */
public class ArmSubsystem implements Mechanism {
  private final ArmIO io;
  private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();

  private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Meters.of(3.0), Meters.of(3.0));
  private final LoggedMechanismLigament2d ligament;
  private final SettledTimer settledTimer = new SettledTimer();

  private Angle targetPosition = ArmConstants.START_ANGLE;
  private boolean holdLatched = false;

  public ArmSubsystem() {
    io =
        switch (Constants.currentMode) {
          case REAL -> new ArmIOReal();
          case SIM -> new ArmIOSim();
          case REPLAY -> new ArmIO() {};
        };

    var root = mechanism.getRoot("Arm", Meters.of(1.5), Meters.of(0.5));
    ligament =
        root.append(
            new LoggedMechanismLigament2d(
                "Arm", ArmConstants.ARM_LENGTH, Radians.zero()));
  }

  /** Reads sensors and logs inputs. Call before commands run. */
  public void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Arm", inputs);
  }

  /** Writes the current target to hardware. Call after commands run. */
  public void applyOutputs() {
    boolean healthy = isHealthy();
    Logger.recordOutput("Arm/Healthy", healthy);
    Logger.recordOutput("Arm/Mechanism2d", mechanism);
    Logger.recordOutputMeasure("Arm/TargetAngle", targetPosition);
    Logger.recordOutput("Arm/AtTarget", isAtTarget());
    Logger.recordOutput("Arm/Settled", isSettled());
    if (!healthy) {
      return;
    }

    // Command the arm toward its target with gravity feedforward.
    Voltage feedforward =
        ArmConstants.GRAVITY_FEEDFORWARD.times(Math.cos(inputs.position.in(Radians)));
    io.setTargetPosition(targetPosition, RadiansPerSecond.zero(), feedforward);
    ligament.setAngle(inputs.position);
  }

  public void simulationPeriodic() {
    io.simulationPeriodic();
  }

  public Angle getPosition() {
    return inputs.position;
  }

  public Angle getTargetPosition() {
    return targetPosition;
  }

  public boolean isHealthy() {
    return inputs.connected
        && inputs.configurationOk
        && SafeMath.isFinite(inputs.position)
        && SafeMath.isFinite(inputs.velocity)
        && SafeMath.isFinite(targetPosition);
  }

  public boolean isAtTarget() {
    return isAtTarget(targetPosition);
  }

  public boolean isAtTarget(Angle target) {
    if (!isHealthy() || !SafeMath.isFinite(target)) {
      return false;
    }
    boolean positionOk =
        inputs.position.minus(target).abs(Radians)
            < ArmConstants.POSITION_TOLERANCE.in(Radians);
    boolean velocityOk =
        inputs.velocity.abs(RadiansPerSecond)
            < ArmConstants.VELOCITY_TOLERANCE.in(RadiansPerSecond);
    return positionOk && velocityOk;
  }

  /** Returns true after the arm stays at its target for the settle time. */
  public boolean isSettled() {
    return settledTimer.update(isAtTarget(), ArmConstants.SETTLE_TIME);
  }

  public boolean isSettledAt(Angle target) {
    return settledTimer.update(isAtTarget(target), ArmConstants.SETTLE_TIME);
  }

  public void setTargetPosition(Angle position) {
    if (!SafeMath.isFinite(position)) {
      return;
    }
    Angle clamped = position;
    if (clamped.lt(ArmConstants.MIN_ANGLE)) {
      clamped = ArmConstants.MIN_ANGLE;
    }
    if (clamped.gt(ArmConstants.MAX_ANGLE)) {
      clamped = ArmConstants.MAX_ANGLE;
    }
    targetPosition = clamped;
    holdLatched = false;
  }

  /** Latches the current position once and holds it. */
  public void holdCurrentPosition() {
    if (!holdLatched && SafeMath.isFinite(inputs.position)) {
      setTargetPosition(inputs.position);
      holdLatched = true;
    }
  }

  public Command holdCurrentPositionCommand() {
    return runRepeatedly(this::holdCurrentPosition).named("Arm Hold");
  }

  public Command goToPositionCommand(Angle position) {
    return runRepeatedly(() -> setTargetPosition(position))
        .named("Arm Move To " + Math.round(position.in(Degrees)) + " deg");
  }
}
