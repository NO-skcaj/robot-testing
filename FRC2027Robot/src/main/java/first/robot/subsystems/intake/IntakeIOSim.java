// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.intake;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Value;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/** Simple simulation implementation for the intake-outtake roller. */
public class IntakeIOSim implements IntakeIO {
  private final DCMotor motor = DCMotor.getKrakenX60(1);
  private Voltage appliedVoltage = Volts.zero();
  private AngularVelocity velocity = RadiansPerSecond.zero();
  private Current current = Amps.zero();

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.velocity = velocity;
    inputs.appliedVoltage = appliedVoltage;
    inputs.current = current;
    inputs.connected = true;
    inputs.configurationOk = true;
  }

  @Override
  public void setVoltage(Voltage voltage) {
    appliedVoltage = voltage;
  }

  @Override
  public void simulationPeriodic() {
    double targetRadiansPerSec =
        motor.freeSpeed
            / IntakeConstants.GEAR_RATIO.in(Value)
            * (appliedVoltage.in(Volts) / motor.nominalVoltage);
    AngularVelocity targetVelocity = RadiansPerSecond.of(targetRadiansPerSec);
    double alpha =
        1.0
            - Math.exp(
                -IntakeConstants.SIMULATION_PERIOD.in(Seconds)
                    / IntakeConstants.SIM_TIME_CONSTANT.in(Seconds));
    velocity = velocity.plus(targetVelocity.minus(velocity).times(alpha));
    current = Amps.of(Math.abs(appliedVoltage.in(Volts)) * 2.0);
  }
}
