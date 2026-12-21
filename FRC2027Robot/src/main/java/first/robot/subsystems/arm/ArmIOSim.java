// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.arm;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Value;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

/** Simulation implementation for the arm using a WPILib single-jointed arm model. */
public class ArmIOSim implements ArmIO {
  private final SingleJointedArmSim armSim =
      new SingleJointedArmSim(
          DCMotor.getKrakenX60(2),
          ArmConstants.GEAR_RATIO.in(Value),
          ArmConstants.ARM_MOI.in(KilogramSquareMeters),
          ArmConstants.ARM_LENGTH.in(Meters),
          ArmConstants.MIN_ANGLE.in(Radians),
          ArmConstants.MAX_ANGLE.in(Radians),
          true,
          ArmConstants.START_ANGLE.in(Radians));

  private Angle targetAngle = ArmConstants.START_ANGLE;
  private Voltage feedforwardVoltage = Volts.zero();
  private Voltage appliedVoltage = Volts.zero();

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    inputs.position = Radians.of(armSim.getAngle());
    inputs.velocity = RadiansPerSecond.of(armSim.getVelocity());
    inputs.appliedVoltage = appliedVoltage;
    inputs.current = Amps.of(armSim.getMotorCurrent());
    inputs.followerCurrent = inputs.current.div(2.0);
    inputs.connected = true;
    inputs.configurationOk = true;
  }

  @Override
  public void setTargetPosition(
      Angle position, AngularVelocity velocity, Voltage feedforward) {
    targetAngle = position;
    feedforwardVoltage = feedforward;
  }

  @Override
  public void simulationPeriodic() {
    Angle position = Radians.of(armSim.getAngle());
    AngularVelocity velocity = RadiansPerSecond.of(armSim.getVelocity());
    Angle error = targetAngle.minus(position);

    Voltage requestedVoltage =
        feedforwardVoltage
            .plus(Volts.of(error.in(Radians) * ArmConstants.SIM_KP))
            .plus(Volts.of(-velocity.in(RadiansPerSecond) * ArmConstants.SIM_KD));

    Voltage batteryVoltage = RobotController.getMeasureBatteryVoltage();
    if (requestedVoltage.gt(batteryVoltage)) {
      requestedVoltage = batteryVoltage;
    }
    if (requestedVoltage.lt(batteryVoltage.unaryMinus())) {
      requestedVoltage = batteryVoltage.unaryMinus();
    }
    appliedVoltage = requestedVoltage;

    armSim.setInputVoltage(appliedVoltage.in(Volts));
    armSim.update(ArmConstants.SIMULATION_PERIOD.in(Seconds));
  }
}
