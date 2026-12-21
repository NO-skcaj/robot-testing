// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.intake;

import static org.wpilib.units.Units.Value;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import first.robot.subsystems.swerve.TunerConstants;
import first.robot.util.PhoenixStatus;
import org.wpilib.units.measure.Voltage;

/** Real hardware implementation for the intake-outtake roller using a CTRE TalonFX. */
public class IntakeIOReal implements IntakeIO {
  private final TalonFX motor = new TalonFX(IntakeConstants.MOTOR_ID, TunerConstants.kCANBus);
  private final VoltageOut request = new VoltageOut(Volts.zero());
  private final boolean configurationOk;

  public IntakeIOReal() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Feedback.SensorToMechanismRatio = IntakeConstants.GEAR_RATIO.in(Value);
    config.CurrentLimits
        .withStatorCurrentLimit(IntakeConstants.STATOR_CURRENT_LIMIT)
        .withStatorCurrentLimitEnable(true)
        .withSupplyCurrentLimit(IntakeConstants.SUPPLY_CURRENT_LIMIT)
        .withSupplyCurrentLimitEnable(true);
    configurationOk =
        PhoenixStatus.applyWithRetry(() -> motor.getConfigurator().apply(config), 3);
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.velocity = motor.getVelocity().getValue();
    inputs.appliedVoltage = motor.getMotorVoltage().getValue();
    inputs.current = motor.getStatorCurrent().getValue();
    inputs.connected = motor.isConnected();
    inputs.configurationOk = configurationOk;
  }

  @Override
  public void setVoltage(Voltage voltage) {
    request.withOutput(voltage);
    motor.setControl(request);
  }
}
