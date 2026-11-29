package frc.robot.subsystems.drivetrain.gyro;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.util.Units;
import frc.robot.subsystems.drivetrain.DrivetrainConstants;
import frc.robot.subsystems.drivetrain.PhoenixOdometryThread;
import java.util.Queue;

public class GyroIOReal implements GyroIO {
  private final Pigeon2 pigeon = new Pigeon2(GyroConstants.kPigeonId, GyroConstants.kCANBus);
  private final StatusSignal<?> yaw = pigeon.getYaw();
  private final Queue<?> yawPositionQueue;
  private final Queue<?> yawTimestampQueue;

  public GyroIOReal() {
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
    inputs.yawPosition = Units.degreesToRotations(yaw.getValueAsDouble());
    inputs.yawTimestamps =
        yawTimestampQueue.stream().mapToDouble(value -> (double) value).toArray();
    inputs.yawPositions = yawPositionQueue.stream()
        .mapToDouble(value -> Units.degreesToRotations((double) value))
        .toArray();
    yawTimestampQueue.clear();
    yawPositionQueue.clear();
  }
}
