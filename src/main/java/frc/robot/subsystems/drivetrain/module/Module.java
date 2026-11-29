package frc.robot.subsystems.drivetrain.module;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import org.littletonrobotics.junction.Logger;

public class Module {
  private final ModuleIO io;
  private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
  private final int index;
  private final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      constants;

  private final Alert driveDisconnectedAlert;
  private final Alert turnDisconnectedAlert;
  private final Alert turnEncoderDisconnectedAlert;
  private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};

  public Module(
      ModuleIO io,
      int index,
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          constants) {
    this.io = io;
    this.index = index;
    this.constants = constants;
    driveDisconnectedAlert = new Alert(
        "Drive motor on module " + Integer.toString(index) + " is cooked.", AlertType.kError);
    turnDisconnectedAlert = new Alert(
        "Turn motor on module " + Integer.toString(index) + " is cooked.", AlertType.kError);
    turnEncoderDisconnectedAlert = new Alert(
        "Turn encoder on module " + Integer.toString(index) + " is cooked.", AlertType.kError);
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Drive/Module" + Integer.toString(index), inputs);

    int sampleCount = inputs.odometryTimestamps.length;
    odometryPositions = new SwerveModulePosition[sampleCount];
    for (int i = 0; i < sampleCount; i++) {
      double positionMeters = (inputs.odometryDrivePositions[i]
              + (inputs.odometryTurnPositions[i]
                  * constants.CouplingGearRatio
                  / constants.DriveMotorGearRatio))
          * constants.WheelRadius
          * 2.0
          * Math.PI;
      double angle = inputs.odometryTurnPositions[i];
      odometryPositions[i] =
          new SwerveModulePosition(positionMeters, Rotation2d.fromRotations(angle));
    }

    driveDisconnectedAlert.set(!inputs.driveConnected);
    turnDisconnectedAlert.set(!inputs.turnConnected);
    turnEncoderDisconnectedAlert.set(!inputs.turnEncoderConnected);
  }

  public void runSetpoint(SwerveModuleState state) {
    state.optimize(Rotation2d.fromRotations(inputs.turnPosition));
    state.cosineScale(Rotation2d.fromRotations(inputs.turnPosition));
    io.setDriveVelocity((state.speedMetersPerSecond / (2.0 * Math.PI * constants.WheelRadius))
        - (inputs.turnVelocityRotPerSec
            * constants.CouplingGearRatio
            / constants.DriveMotorGearRatio));
    io.setTurnPosition(state.angle.getRotations());
  }

  public void runCharacterization(double output) {
    io.setDriveOpenLoop(output);
    io.setTurnPosition(0);
  }

  public void stop() {
    io.setDriveOpenLoop(0.0);
    io.setTurnOpenLoop(0.0);
  }

  public double getPositionMeters() {
    return (inputs.drivePositionRot
            + (inputs.turnPosition * constants.CouplingGearRatio / constants.DriveMotorGearRatio))
        * constants.WheelRadius
        * 2
        * Math.PI;
  }

  public double getVelocityMetersPerSec() {
    return inputs.driveVelocityRotPerSec * constants.WheelRadius * 2 * Math.PI;
  }

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
        getPositionMeters(), Rotation2d.fromRotations(inputs.turnPosition));
  }

  public SwerveModuleState getState() {
    return new SwerveModuleState(
        getVelocityMetersPerSec(), Rotation2d.fromRotations(inputs.turnPosition));
  }

  public SwerveModulePosition[] getOdometryPositions() {
    return odometryPositions;
  }

  public double[] getOdometryTimestamps() {
    return inputs.odometryTimestamps;
  }

  public double getWheelRadiusCharacterizationPosition() {
    return inputs.drivePositionRot;
  }

  public double getFFCharacterizationVelocity() {
    return inputs.driveVelocityRotPerSec;
  }
}
