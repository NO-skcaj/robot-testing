// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.swerve;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import first.robot.Constants;
import first.robot.util.SafeMath;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;

/** Swerve drivetrain subsystem with CTRE hardware and AdvantageKit logging. */
public class SwerveSubsystem implements Mechanism {
  private final SwerveIO io;
  private final SwerveIOInputsAutoLogged inputs = new SwerveIOInputsAutoLogged();

  public SwerveSubsystem() {
    io =
        switch (Constants.currentMode) {
          case REAL -> new SwerveIOReal();
          case SIM -> new SwerveIOSim();
          case REPLAY -> new SwerveIO() {};
        };
    io.seedFieldCentric();
  }

  /** Reads sensors and logs inputs. Call before commands run. */
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Swerve", inputs);

    Pose2d pose = new Pose2d(inputs.poseX, inputs.poseY, new Rotation2d(inputs.poseRotation));
    Logger.recordOutput("Swerve/Pose", pose);

    LinearVelocity speed =
        MetersPerSecond.of(
            Math.hypot(
                inputs.velocityVx.in(MetersPerSecond), inputs.velocityVy.in(MetersPerSecond)));
    Logger.recordOutputMeasure("Swerve/Speed", speed);
  }

  public void simulationPeriodic() {
    io.simulationPeriodic();
  }

  public void driveFieldCentric(
      LinearVelocity vx, LinearVelocity vy, AngularVelocity omega) {
    if (!SafeMath.isFinite(vx) || !SafeMath.isFinite(vy) || !SafeMath.isFinite(omega)) {
      return;
    }
    io.setFieldCentricVelocity(vx, vy, omega);
  }

  public void driveRobotRelative(ChassisVelocities velocities) {
    if (velocities == null
        || !SafeMath.isFinite(velocities.vx)
        || !SafeMath.isFinite(velocities.vy)
        || !SafeMath.isFinite(velocities.omega)) {
      return;
    }
    io.setRobotRelativeVelocity(
        MetersPerSecond.of(velocities.vx),
        MetersPerSecond.of(velocities.vy),
        RadiansPerSecond.of(velocities.omega));
  }

  public ChassisVelocities getMeasuredRobotRelativeVelocity() {
    return new ChassisVelocities(
        inputs.velocityVx, inputs.velocityVy, inputs.velocityOmega);
  }

  public void seedFieldCentric() {
    io.seedFieldCentric();
  }

  /**
   * Resets the pose and robot heading. Do not call seedFieldCentric after this, because that
   * overwrites the heading with the operator-perspective zero direction.
   */
  public void resetPose(Pose2d pose) {
    if (pose == null) {
      return;
    }
    io.resetPose(pose);
  }

  public void addVisionMeasurement(
      Pose2d pose,
      Time timestamp,
      Distance xStdDev,
      Distance yStdDev,
      Angle headingStdDev) {
    io.addVisionMeasurement(pose, timestamp, xStdDev, yStdDev, headingStdDev);
  }

  public boolean isHealthy() {
    return SafeMath.isFinite(inputs.poseX)
        && SafeMath.isFinite(inputs.poseY)
        && SafeMath.isFinite(inputs.poseRotation)
        && SafeMath.isFinite(inputs.velocityVx)
        && SafeMath.isFinite(inputs.velocityVy)
        && SafeMath.isFinite(inputs.velocityOmega);
  }

  public Angle getHeading() {
    return inputs.poseRotation;
  }

  public Pose2d getPose() {
    return new Pose2d(inputs.poseX, inputs.poseY, new Rotation2d(inputs.poseRotation));
  }

  public void stopNow() {
    driveFieldCentric(
        MetersPerSecond.zero(), MetersPerSecond.zero(), RadiansPerSecond.zero());
  }

  public Command stopCommand() {
    return runRepeatedly(this::stopNow).named("Swerve Stop");
  }

  public Command resetHeadingCommand() {
    return run(
            coroutine ->
                io.resetPose(
                    new Pose2d(inputs.poseX, inputs.poseY, new Rotation2d(Radians.zero()))))
        .named("Swerve Reset Heading");
  }

  public Command driveFieldCentricCommand(
      Supplier<LinearVelocity> vx,
      Supplier<LinearVelocity> vy,
      Supplier<AngularVelocity> omega) {
    return runRepeatedly(() -> driveFieldCentric(vx.get(), vy.get(), omega.get()))
        .named("Swerve Field Centric Drive");
  }

  public void close() {
    io.close();
  }
}
