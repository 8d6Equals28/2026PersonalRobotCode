package frc.robot.commands;

import java.util.Arrays;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drivetrain.drive.Drive;

public class AlignPoses {
  private AlignPoses() {}

  public static final Pose2d POSE_1 = new Pose2d(15.0, 6.0, Rotation2d.fromDegrees(0));
  public static final Pose2d POSE_2 = new Pose2d(14.1, 5.3, Rotation2d.fromDegrees(67));
  public static final Pose2d POSE_3 = new Pose2d(13.9, 6.8, Rotation2d.fromDegrees(180));
  public static final Pose2d POSE_4 = new Pose2d(15.0, 6.0, Rotation2d.fromDegrees(0));
  public static final Pose2d POSE_5 = new Pose2d(15.0, 6.0, Rotation2d.fromDegrees(0));
  public static final Pose2d POSE_6 = new Pose2d(15.0, 6.0, Rotation2d.fromDegrees(0));
  public static final Pose2d POSE_7 = new Pose2d(15.0, 6.0, Rotation2d.fromDegrees(0));

  public static Command driveTo(Drive drive, Pose2d pose) {
    return new SimpleDriveToPose(drive, pose);
  }

  public static Command sequence(Drive drive, Pose2d... poses) {
    return Commands.sequence(
        Arrays.stream(poses).map(pose -> driveTo(drive, pose)).toArray(Command[]::new));
  }

  public static Command sequence123(Drive drive) {
    return sequence(drive, POSE_1, POSE_2, POSE_3);
  }
}