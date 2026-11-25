package frc.robot.subsystems.drivetrain.gyro;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.Pigeon2Configuration;

public class GyroConstants {
  public static final int Pigeon2Id = 0;
  public static final CANBus kCANBus = new CANBus("Default Name", "./logs/example.hoot");

  public static final Pigeon2Configuration Pigeon2Configs = null;
}
