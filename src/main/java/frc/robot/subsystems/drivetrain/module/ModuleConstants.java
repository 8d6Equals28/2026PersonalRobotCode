package frc.robot.subsystems.drivetrain.module;

import com.ctre.phoenix6.CANBus;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;

public class ModuleConstants {
  public static final CANBus kCANBus = new CANBus("Default Name", "./logs/example.hoot");

  public static final double driveKPSim = 0.05;
  public static final double driveKDSim = 0.0;
  public static final double driveKSSim = 0.0;
  public static final double driveKVRotSim = 0.91035;
  public static final double driveKVSim = 1.0 / (Units.rotationsToRadians(1.0 / driveKVRotSim));
  public static final double turnKPSim = 8.0;
  public static final double turnKDSim = 0.0;
  public static final DCMotor driveGearboxSim = DCMotor.getKrakenX60Foc(1);
  public static final DCMotor turnGearboxSim = DCMotor.getKrakenX60Foc(1);
}
