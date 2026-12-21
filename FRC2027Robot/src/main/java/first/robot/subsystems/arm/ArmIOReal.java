// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.arm;

import static org.wpilib.units.Units.Value;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import first.robot.subsystems.swerve.TunerConstants;
import first.robot.util.PhoenixStatus;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

/** Real hardware implementation for the two-motor arm using CTRE TalonFX motors. */
public class ArmIOReal implements ArmIO {
  private final TalonFX motor = new TalonFX(ArmConstants.MOTOR_ID, TunerConstants.kCANBus);
  private final TalonFX followerMotor =
      new TalonFX(ArmConstants.FOLLOWER_MOTOR_ID, TunerConstants.kCANBus);
  private final MotionMagicVoltage request = new MotionMagicVoltage(ArmConstants.START_ANGLE);
  private final Follower followerRequest =
      new Follower(ArmConstants.MOTOR_ID, MotorAlignmentValue.Opposed);
  private final boolean configurationOk;
  private final boolean followerConfigurationOk;

  public ArmIOReal() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Feedback.SensorToMechanismRatio = ArmConstants.GEAR_RATIO.in(Value);
    config.CurrentLimits
        .withStatorCurrentLimit(ArmConstants.STATOR_CURRENT_LIMIT)
        .withStatorCurrentLimitEnable(true)
        .withSupplyCurrentLimit(ArmConstants.SUPPLY_CURRENT_LIMIT)
        .withSupplyCurrentLimitEnable(true);
    config.Slot0.withKP(ArmConstants.KP)
        .withKD(ArmConstants.KD)
        .withKS(ArmConstants.KS)
        .withKV(ArmConstants.KV)
        .withKA(ArmConstants.KA)
        .withGravityType(GravityTypeValue.Arm_Cosine);
    config.MotionMagic
        .withMotionMagicCruiseVelocity(ArmConstants.CRUISE_VELOCITY)
        .withMotionMagicAcceleration(ArmConstants.ACCELERATION);
    configurationOk =
        PhoenixStatus.applyWithRetry(() -> motor.getConfigurator().apply(config), 3);

    var followerConfig = new TalonFXConfiguration();
    followerConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    followerConfig.CurrentLimits
        .withStatorCurrentLimit(ArmConstants.STATOR_CURRENT_LIMIT)
        .withStatorCurrentLimitEnable(true)
        .withSupplyCurrentLimit(ArmConstants.SUPPLY_CURRENT_LIMIT)
        .withSupplyCurrentLimitEnable(true);
    followerConfigurationOk =
        PhoenixStatus.applyWithRetry(
            () -> followerMotor.getConfigurator().apply(followerConfig), 3);
    // Change to Aligned if both arm motors turn the same direction.
    if (followerConfigurationOk) {
      followerMotor.setControl(followerRequest);
    }
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    inputs.position = motor.getPosition().getValue();
    inputs.velocity = motor.getVelocity().getValue();
    inputs.appliedVoltage = motor.getMotorVoltage().getValue();
    inputs.current = motor.getStatorCurrent().getValue();
    inputs.followerCurrent = followerMotor.getStatorCurrent().getValue();
    inputs.connected = motor.isConnected() && followerMotor.isConnected();
    inputs.configurationOk = configurationOk && followerConfigurationOk;
  }

  @Override
  public void setTargetPosition(
      Angle position, AngularVelocity velocity, Voltage feedforward) {
    request.withPosition(position).withFeedForward(feedforward);
    motor.setControl(request);
  }
}
