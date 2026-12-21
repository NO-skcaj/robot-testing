// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.swerve;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveRequest;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;

/** Real hardware implementation for the CTRE swerve drivetrain. */
public class SwerveIOReal implements SwerveIO {
  protected final SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drivetrain;

  private final SwerveRequest.FieldCentric fieldCentric =
      new SwerveRequest.FieldCentric()
          .withDriveRequestType(
              com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType.Velocity)
          .withSteerRequestType(
              com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType.Position);

  private final SwerveRequest.RobotCentric robotCentric =
      new SwerveRequest.RobotCentric()
          .withDriveRequestType(
              com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType.Velocity)
          .withSteerRequestType(
              com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType.Position);

  public SwerveIOReal() {
    drivetrain =
        new SwerveDrivetrain<>(
            TalonFX::new,
            TalonFX::new,
            CANcoder::new,
            TunerConstants.DrivetrainConstants,
            TunerConstants.FrontLeft,
            TunerConstants.FrontRight,
            TunerConstants.BackLeft,
            TunerConstants.BackRight);
  }

  @Override
  public void updateInputs(SwerveIOInputs inputs) {
    var state = drivetrain.getState();

    inputs.poseX = state.Pose.getMeasureX();
    inputs.poseY = state.Pose.getMeasureY();
    inputs.poseRotation = state.Pose.getRotation().getMeasure();

    inputs.velocityVx = MetersPerSecond.of(state.Velocity.vx);
    inputs.velocityVy = MetersPerSecond.of(state.Velocity.vy);
    inputs.velocityOmega = RadiansPerSecond.of(state.Velocity.omega);

    var frontLeft = state.ModuleVelocities[0];
    inputs.frontLeftModuleSpeed = MetersPerSecond.of(frontLeft.velocity);
    inputs.frontLeftModuleAngle = frontLeft.angle.getMeasure();

    var frontRight = state.ModuleVelocities[1];
    inputs.frontRightModuleSpeed = MetersPerSecond.of(frontRight.velocity);
    inputs.frontRightModuleAngle = frontRight.angle.getMeasure();

    var backLeft = state.ModuleVelocities[2];
    inputs.backLeftModuleSpeed = MetersPerSecond.of(backLeft.velocity);
    inputs.backLeftModuleAngle = backLeft.angle.getMeasure();

    var backRight = state.ModuleVelocities[3];
    inputs.backRightModuleSpeed = MetersPerSecond.of(backRight.velocity);
    inputs.backRightModuleAngle = backRight.angle.getMeasure();

    inputs.odometryFrequency = drivetrain.getOdometryFrequencyMeasure();
    inputs.timestamp = Seconds.of(state.Timestamp);
  }

  @Override
  public void setFieldCentricVelocity(
      LinearVelocity vx, LinearVelocity vy, AngularVelocity omega) {
    fieldCentric.withVelocityX(vx).withVelocityY(vy).withRotationalRate(omega);
    drivetrain.setControl(fieldCentric);
  }

  @Override
  public void setRobotRelativeVelocity(
      LinearVelocity vx, LinearVelocity vy, AngularVelocity omega) {
    robotCentric.withVelocityX(vx).withVelocityY(vy).withRotationalRate(omega);
    drivetrain.setControl(robotCentric);
  }

  @Override
  public void seedFieldCentric() {
    drivetrain.seedFieldCentric();
  }

  @Override
  public void resetPose(Pose2d pose) {
    drivetrain.resetPose(pose);
  }

  @Override
  public void addVisionMeasurement(
      Pose2d pose,
      Time timestamp,
      Distance xStdDev,
      Distance yStdDev,
      Angle headingStdDev) {
    drivetrain.addVisionMeasurement(
        pose,
        timestamp.in(Seconds),
        VecBuilder.fill(
            xStdDev.in(Meters), yStdDev.in(Meters), headingStdDev.in(Radians)));
  }

  @Override
  public void close() {
    drivetrain.close();
  }
}
