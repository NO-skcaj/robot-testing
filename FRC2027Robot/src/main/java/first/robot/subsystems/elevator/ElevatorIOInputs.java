// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.elevator;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Volts;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Voltage;

/** AdvantageKit auto-logged inputs for the elevator. */
@AutoLog
public class ElevatorIOInputs {
  public Distance height = Meters.zero();
  public LinearVelocity velocity = MetersPerSecond.zero();
  public Voltage appliedVoltage = Volts.zero();
  public Current current = Amps.zero();
  public boolean connected = true;
  public boolean configurationOk = true;
}
