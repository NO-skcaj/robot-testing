// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.elevator;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Value;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import first.robot.subsystems.swerve.TunerConstants;
import first.robot.util.PhoenixStatus;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;

/** Real hardware implementation for the elevator using a CTRE TalonFX. */
public class ElevatorIOReal implements ElevatorIO {
  private final TalonFX motor = new TalonFX(ElevatorConstants.MOTOR_ID, TunerConstants.kCANBus);
  private final MotionMagicVoltage request =
      new MotionMagicVoltage(Rotations.zero());
  private final boolean configurationOk;

  public ElevatorIOReal() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Feedback.SensorToMechanismRatio = ElevatorConstants.GEAR_RATIO.in(Value);
    config.CurrentLimits
        .withStatorCurrentLimit(ElevatorConstants.STATOR_CURRENT_LIMIT)
        .withStatorCurrentLimitEnable(true)
        .withSupplyCurrentLimit(ElevatorConstants.SUPPLY_CURRENT_LIMIT)
        .withSupplyCurrentLimitEnable(true);
    config.Slot0.withKP(ElevatorConstants.KP)
        .withKD(ElevatorConstants.KD)
        .withKS(ElevatorConstants.KS)
        .withKV(ElevatorConstants.KV)
        .withKA(ElevatorConstants.KA)
        .withGravityType(GravityTypeValue.Elevator_Static);
    config.MotionMagic
        .withMotionMagicCruiseVelocity(
            RotationsPerSecond.of(
                ElevatorConstants.CRUISE_VELOCITY.in(MetersPerSecond)
                    / ElevatorConstants.DRUM_CIRCUMFERENCE.in(Meters)))
        .withMotionMagicAcceleration(
            RotationsPerSecondPerSecond.of(
                ElevatorConstants.ACCELERATION.in(MetersPerSecondPerSecond)
                    / ElevatorConstants.DRUM_CIRCUMFERENCE.in(Meters)));
    configurationOk =
        PhoenixStatus.applyWithRetry(() -> motor.getConfigurator().apply(config), 3);
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.height =
        Meters.of(
            motor.getPosition().getValue().in(Rotations)
                * ElevatorConstants.DRUM_CIRCUMFERENCE.in(Meters));
    inputs.velocity =
        MetersPerSecond.of(
            motor.getVelocity().getValue().in(RotationsPerSecond)
                * ElevatorConstants.DRUM_CIRCUMFERENCE.in(Meters));
    inputs.appliedVoltage = motor.getMotorVoltage().getValue();
    inputs.current = motor.getStatorCurrent().getValue();
    inputs.connected = motor.isConnected();
    inputs.configurationOk = configurationOk;
  }

  @Override
  public void setTargetHeight(Distance height, Voltage feedforward) {
    Angle targetAngle =
        Rotations.of(
            height.in(Meters) / ElevatorConstants.DRUM_CIRCUMFERENCE.in(Meters));
    request.withPosition(targetAngle).withFeedForward(feedforward);
    motor.setControl(request);
  }
}
