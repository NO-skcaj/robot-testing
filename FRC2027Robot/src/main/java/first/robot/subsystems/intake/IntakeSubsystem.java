// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.intake;

import static org.wpilib.units.Units.Volts;

import first.robot.Constants;
import first.robot.util.SafeMath;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.units.measure.Voltage;

/** Intake-outtake roller subsystem with AdvantageKit IO logging. */
public class IntakeSubsystem implements Mechanism {
  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

  private Voltage targetVoltage = Volts.zero();

  public IntakeSubsystem() {
    io =
        switch (Constants.currentMode) {
          case REAL -> new IntakeIOReal();
          case SIM -> new IntakeIOSim();
          case REPLAY -> new IntakeIO() {};
        };
  }

  /** Reads sensors and logs inputs. Call before commands run. */
  public void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);
  }

  /** Writes the current target voltage to hardware. Call after commands run. */
  public void applyOutputs() {
    boolean healthy = isHealthy();
    Logger.recordOutput("Intake/Healthy", healthy);
    Logger.recordOutputMeasure("Intake/TargetVoltage", targetVoltage);
    if (!healthy) {
      return;
    }
    io.setVoltage(targetVoltage);
  }

  public void simulationPeriodic() {
    io.simulationPeriodic();
  }

  public boolean isHealthy() {
    return inputs.connected
        && inputs.configurationOk
        && SafeMath.isFinite(inputs.velocity)
        && SafeMath.isFinite(targetVoltage);
  }

  public void setVoltage(Voltage voltage) {
    if (!SafeMath.isFinite(voltage)) {
      return;
    }
    double max = IntakeConstants.MAX_VOLTAGE.in(Volts);
    double value = voltage.in(Volts);
    if (value > max) {
      voltage = Volts.of(max);
    }
    if (value < -max) {
      voltage = Volts.of(-max);
    }
    targetVoltage = voltage;
  }

  public void intake() {
    setVoltage(IntakeConstants.INTAKE_VOLTAGE);
  }

  public void outtake() {
    setVoltage(IntakeConstants.OUTTAKE_VOLTAGE);
  }

  public void stop() {
    setVoltage(Volts.zero());
  }

  public Command intakeCommand() {
    return runRepeatedly(this::intake).named("Intake");
  }

  public Command outtakeCommand() {
    return runRepeatedly(this::outtake).named("Outtake");
  }

  public Command stopCommand() {
    return runRepeatedly(this::stop).named("Intake Stop");
  }
}
