package frc.robot.subsystems.drivetrain.gyro;

import java.util.Queue;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import frc.robot.subsystems.drivetrain.DrivetrainConstants;
import frc.robot.subsystems.drivetrain.PhoenixOdometryThread;

public class GyroIOPigeon2 implements GyroIO {
  private final Pigeon2 pigeon = new Pigeon2(GyroConstants.kPigeonId, GyroConstants.kCANBus);
  private final StatusSignal<?> yaw = pigeon.getYaw();
  private final Queue<?> yawPositionQueue;
  private final Queue<?> yawTimestampQueue;

  public GyroIOPigeon2() {
    if (GyroConstants.Pigeon2Configs != null) {
      pigeon.getConfigurator().apply(GyroConstants.Pigeon2Configs);
    } else {
      pigeon.getConfigurator().apply(new Pigeon2Configuration());
    }

    pigeon.getConfigurator().setYaw(0.0);
    yaw.setUpdateFrequency(DrivetrainConstants.odomFrequency);
    pigeon.optimizeBusUtilization();
    yawTimestampQueue = PhoenixOdometryThread.getInstance().makeTimestampQueue();
    yawPositionQueue = PhoenixOdometryThread.getInstance().registerSignal(yaw.clone());
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    inputs.connected = BaseStatusSignal.refreshAll(yaw).equals(StatusCode.OK);
    inputs.yawPosition = yaw.getValueAsDouble();
    yawTimestampQueue.stream().mapToDouble(value -> (double) value).toArray();
    inputs.yawPositions = yawPositionQueue.stream()
        .mapToDouble(value -> Units.degreesToRotations((double) value))
        .toArray();
    yawTimestampQueue.clear();
    yawPositionQueue.clear();
  }
}
