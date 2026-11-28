package frc.robot.subsystems.drivetrain.module;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class ModuleIOSim implements ModuleIO {
  private final DCMotorSim driveSim;
  private final DCMotorSim turnSim;

  private boolean driveClosedLoop = false;
  private boolean turnClosedLoop = false;
  private PIDController driveController =
      new PIDController(ModuleConstants.driveKPSim, 0, ModuleConstants.driveKDSim);
  private PIDController turnController =
      new PIDController(ModuleConstants.turnKPSim, 0, ModuleConstants.turnKDSim);
  private double driveFFVolts;
  private double driveAppliedVolts = 0.0;
  private double turnAppliedVolts = 0.0;

  public ModuleIOSim(
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          constants) {
    driveSim = new DCMotorSim(
        LinearSystemId.createDCMotorSystem(
            ModuleConstants.driveGearboxSim, constants.DriveInertia, constants.DriveMotorGearRatio),
        ModuleConstants.driveGearboxSim);
    turnSim = new DCMotorSim(
        LinearSystemId.createDCMotorSystem(
            ModuleConstants.turnGearboxSim, constants.SteerInertia, constants.SteerMotorGearRatio),
        ModuleConstants.turnGearboxSim);
    turnController.enableContinuousInput(-0.5, 0.5);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    if (driveClosedLoop) {
      driveAppliedVolts = driveFFVolts
          + driveController.calculate(
              Units.radiansToRotations(driveSim.getAngularVelocityRadPerSec()));
    } else {
      driveController.reset();
    }
    if (turnClosedLoop) {
      turnAppliedVolts =
          turnController.calculate(Units.radiansToRotations(turnSim.getAngularPositionRad()));
    } else {
      turnController.reset();
    }

    driveSim.setInputVoltage(MathUtil.clamp(driveAppliedVolts, -12.0, 12.0));
    turnSim.setInputVoltage(MathUtil.clamp(turnAppliedVolts, -12.0, 12.0));
    driveSim.update(0.02);
    turnSim.update(0.02);

    inputs.driveConnected = true;
    inputs.drivePositionRot = Units.radiansToRotations(driveSim.getAngularPositionRad());
    inputs.driveVelocityRotPerSec =
        Units.radiansToRotations(driveSim.getAngularVelocityRadPerSec());
    inputs.driveAppliedVolts = MathUtil.clamp(driveAppliedVolts, -12.0, 12.0);
    inputs.driveCurrentAmps = Math.abs(driveSim.getCurrentDrawAmps());

    inputs.turnConnected = true;
    inputs.turnEncoderConnected = true;
    inputs.turnAbsolutePosition = Units.radiansToRotations(turnSim.getAngularPositionRad());
    inputs.turnPosition = Units.radiansToRotations(turnSim.getAngularPositionRad());
    inputs.turnVelocityRotPerSec = Units.radiansToRotations(turnSim.getAngularVelocityRadPerSec());
    inputs.turnAppliedVolts = turnAppliedVolts;
    inputs.turnCurrentAmps = Math.abs(turnSim.getCurrentDrawAmps());

    inputs.odometryTimestamps = new double[] {Timer.getFPGATimestamp()};
    inputs.odometryDrivePositions = new double[] {inputs.drivePositionRot};
    inputs.odometryTurnPositions = new double[] {inputs.turnPosition};
  }

  @Override
  public void setDriveOpenLoop(double output) {
    driveClosedLoop = false;
    driveAppliedVolts = output;
  }

  @Override
  public void setTurnOpenLoop(double output) {
    turnClosedLoop = false;
    turnAppliedVolts = output;
  }

  @Override
  public void setDriveVelocity(double velocityRotPerSec) {
    driveClosedLoop = true;
    driveFFVolts = ModuleConstants.driveKSSim * Math.signum(velocityRotPerSec)
        + ModuleConstants.driveKVRotSim * velocityRotPerSec;
    driveController.setSetpoint(velocityRotPerSec);
  }

  @Override
  public void setTurnPosition(double rotation) {
    turnClosedLoop = true;
    turnController.setSetpoint(rotation);
  }
}
