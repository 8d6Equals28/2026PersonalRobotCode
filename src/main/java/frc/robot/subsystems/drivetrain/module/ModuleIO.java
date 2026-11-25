package frc.robot.subsystems.drivetrain.module;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.math.geometry.Rotation2d;

public interface ModuleIO {
  @AutoLog
  public static class ModuleIOInputs {
    public boolean driveConnected = false;
    public double drivePositionRot = 0.0;
    public double driveVelocityRotPerSec = 0.0;
    public double driveAppliedVolts = 0.0;
    public double driveCurrentAmps = 0.0;

    public boolean turnConnected = false;
    public boolean turnEncoderConnected = false;
    public double turnAbsolutePosition = 0;
    public double turnPosition = 0;
    public double turnVelocityRotPerSec = 0.0;
    public double turnAppliedVolts = 0.0;
    public double turnCurrentAmps = 0.0;

    public double[] odometryTimestamps = new double[] {};
    public double[] odometryDrivePositions = new double[] {};
    public double[] odometryTurnPositions = new double[] {};
  }

  public default void updateInputs(ModuleIOInputs inputs) {}

  public default void setDriveOpenLoop(double output) {}

  public default void setTurnOpenLoop(double output) {}

  public default void setDriveVelocity(double velocityRadPerSec) {}

  public default void setTurnPosition(double rotation) {}
}
