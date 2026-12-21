// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.swerve;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Value;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

/**
 * CTRE swerve project constants, in the layout produced by the Tuner X Swerve Project Generator.
 * Update the CAN IDs, offsets, and gains for the real robot before deploying.
 */
public final class TunerConstants {
  public static final CANBus kCANBus = new CANBus("can");
  public static final LinearVelocity kSpeedAt12Volts = MetersPerSecond.of(5.0);
  private static final Dimensionless kDriveMotorGearRatio = Value.of(6.75);
  private static final Dimensionless kSteerMotorGearRatio = Value.of(150.0 / 7.0);
  private static final Dimensionless kCouplingGearRatio = Value.of(3.5714285714285716);

  // Both sets of gains need to be tuned to your individual robot.
  private static final Slot0Configs steerGains =
      new Slot0Configs()
          .withKP(100)
          .withKI(0)
          .withKD(0.5)
          .withKS(0.1)
          .withKV(1.91)
          .withKA(0)
          .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);

  private static final Slot0Configs driveGains =
      new Slot0Configs().withKP(0.1).withKI(0).withKD(0).withKS(0).withKV(0.124);

  private static TalonFXConfiguration driveInitialConfigs() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.CurrentLimits
        .withStatorCurrentLimit(Amps.of(80.0))
        .withStatorCurrentLimitEnable(true)
        .withSupplyCurrentLimit(Amps.of(60.0))
        .withSupplyCurrentLimitEnable(true);
    return config;
  }

  private static TalonFXConfiguration steerInitialConfigs() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.CurrentLimits
        .withStatorCurrentLimit(Amps.of(40.0))
        .withStatorCurrentLimitEnable(true)
        .withSupplyCurrentLimit(Amps.of(30.0))
        .withSupplyCurrentLimitEnable(true);
    return config;
  }

  private static final SwerveModuleConstantsFactory<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      ConstantCreator =
          new SwerveModuleConstantsFactory<
                  TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
              .withDriveMotorGearRatio(kDriveMotorGearRatio.in(Value))
              .withSteerMotorGearRatio(kSteerMotorGearRatio.in(Value))
              .withCouplingGearRatio(kCouplingGearRatio.in(Value))
              .withWheelRadius(Meters.of(0.0508))
              .withSteerMotorGains(steerGains)
              .withDriveMotorGains(driveGains)
              .withSteerMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
              .withDriveMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
              .withSlipCurrent(Amps.of(120.0))
              .withSpeedAt12Volts(kSpeedAt12Volts)
              .withDriveMotorType(DriveMotorArrangement.TalonFX_Integrated)
              .withSteerMotorType(SteerMotorArrangement.TalonFX_Integrated)
              .withFeedbackSource(SteerFeedbackType.FusedCANcoder)
              .withDriveMotorInitialConfigs(driveInitialConfigs())
              .withSteerMotorInitialConfigs(steerInitialConfigs())
              .withEncoderInitialConfigs(new CANcoderConfiguration())
              .withSteerInertia(KilogramSquareMeters.of(0.001))
              .withDriveInertia(KilogramSquareMeters.of(0.001))
              .withSteerFrictionVoltage(Volts.of(0.2))
              .withDriveFrictionVoltage(Volts.of(0.2));

  // Drivetrain-wide constants
  public static final SwerveDrivetrainConstants DrivetrainConstants =
      new SwerveDrivetrainConstants().withNetwork(kCANBus).withPigeon2Id(0);

  // Front Left
  private static final int kFrontLeftDriveMotorId = 1;
  private static final int kFrontLeftSteerMotorId = 5;
  private static final int kFrontLeftEncoderId = 9;
  private static final Angle kFrontLeftEncoderOffset = Rotations.of(0.0);

  // Front Right
  private static final int kFrontRightDriveMotorId = 2;
  private static final int kFrontRightSteerMotorId = 6;
  private static final int kFrontRightEncoderId = 10;
  private static final Angle kFrontRightEncoderOffset = Rotations.of(0.0);

  // Back Left
  private static final int kBackLeftDriveMotorId = 3;
  private static final int kBackLeftSteerMotorId = 7;
  private static final int kBackLeftEncoderId = 11;
  private static final Angle kBackLeftEncoderOffset = Rotations.of(0.0);

  // Back Right
  private static final int kBackRightDriveMotorId = 4;
  private static final int kBackRightSteerMotorId = 8;
  private static final int kBackRightEncoderId = 12;
  private static final Angle kBackRightEncoderOffset = Rotations.of(0.0);

  private static final Distance kFrontLeftXPos = Meters.of(0.2975);
  private static final Distance kFrontLeftYPos = Meters.of(0.2975);
  private static final Distance kFrontRightXPos = Meters.of(0.2975);
  private static final Distance kFrontRightYPos = Meters.of(-0.2975);
  private static final Distance kBackLeftXPos = Meters.of(-0.2975);
  private static final Distance kBackLeftYPos = Meters.of(0.2975);
  private static final Distance kBackRightXPos = Meters.of(-0.2975);
  private static final Distance kBackRightYPos = Meters.of(-0.2975);

  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      FrontLeft =
          ConstantCreator.createModuleConstants(
              kFrontLeftSteerMotorId,
              kFrontLeftDriveMotorId,
              kFrontLeftEncoderId,
              kFrontLeftEncoderOffset,
              kFrontLeftXPos,
              kFrontLeftYPos,
              false,
              false,
              false);

  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      FrontRight =
          ConstantCreator.createModuleConstants(
              kFrontRightSteerMotorId,
              kFrontRightDriveMotorId,
              kFrontRightEncoderId,
              kFrontRightEncoderOffset,
              kFrontRightXPos,
              kFrontRightYPos,
              false,
              false,
              false);

  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      BackLeft =
          ConstantCreator.createModuleConstants(
              kBackLeftSteerMotorId,
              kBackLeftDriveMotorId,
              kBackLeftEncoderId,
              kBackLeftEncoderOffset,
              kBackLeftXPos,
              kBackLeftYPos,
              false,
              false,
              false);

  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      BackRight =
          ConstantCreator.createModuleConstants(
              kBackRightSteerMotorId,
              kBackRightDriveMotorId,
              kBackRightEncoderId,
              kBackRightEncoderOffset,
              kBackRightXPos,
              kBackRightYPos,
              false,
              false,
              false);

  private TunerConstants() {}
}
