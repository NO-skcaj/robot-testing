// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.elevator;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Value;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Voltage;

/** Simulation implementation for the elevator using a WPILib elevator model. */
public class ElevatorIOSim implements ElevatorIO {
  private final ElevatorSim elevatorSim =
      new ElevatorSim(
          DCMotor.getKrakenX60(1),
          ElevatorConstants.GEAR_RATIO.in(Value),
          ElevatorConstants.CARRIAGE_MASS.in(Kilograms),
          ElevatorConstants.DRUM_RADIUS.in(Meters),
          ElevatorConstants.MIN_HEIGHT.in(Meters),
          ElevatorConstants.MAX_HEIGHT.in(Meters),
          true,
          ElevatorConstants.START_HEIGHT.in(Meters));

  private Distance targetHeight = ElevatorConstants.START_HEIGHT;
  private Voltage feedforwardVoltage = Volts.zero();
  private Voltage appliedVoltage = Volts.zero();

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.height = Meters.of(elevatorSim.getPosition());
    inputs.velocity = MetersPerSecond.of(elevatorSim.getVelocity());
    inputs.appliedVoltage = appliedVoltage;
    inputs.current = Amps.of(elevatorSim.getMotorCurrent());
    inputs.connected = true;
    inputs.configurationOk = true;
  }

  @Override
  public void setTargetHeight(Distance height, Voltage feedforward) {
    targetHeight = height;
    feedforwardVoltage = feedforward;
  }

  @Override
  public void simulationPeriodic() {
    Distance height = Meters.of(elevatorSim.getPosition());
    LinearVelocity velocity = MetersPerSecond.of(elevatorSim.getVelocity());
    Distance error = targetHeight.minus(height);

    Voltage requestedVoltage =
        feedforwardVoltage
            .plus(Volts.of(error.in(Meters) * ElevatorConstants.SIM_KP))
            .plus(Volts.of(-velocity.in(MetersPerSecond) * ElevatorConstants.SIM_KD));

    Voltage batteryVoltage = RobotController.getMeasureBatteryVoltage();
    if (requestedVoltage.gt(batteryVoltage)) {
      requestedVoltage = batteryVoltage;
    }
    if (requestedVoltage.lt(batteryVoltage.unaryMinus())) {
      requestedVoltage = batteryVoltage.unaryMinus();
    }
    appliedVoltage = requestedVoltage;

    elevatorSim.setInputVoltage(appliedVoltage.in(Volts));
    elevatorSim.update(ElevatorConstants.SIMULATION_PERIOD.in(Seconds));
  }
}
