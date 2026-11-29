package frc.robot.subsystems.drivetrain.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;

public class VisionConstants {
  public static AprilTagFieldLayout aprilTagLayout =
      AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

  public static String camera0Name = "Jessie0";
  public static String camera1Name = "Jessie1";
  public static String camera2Name = "Jessie2";

  public static Transform3d robotToCamera0 =
      new Transform3d(0.292, 0.252, 0.220, new Rotation3d(0, Math.PI / 3, Math.toRadians(180)));
  public static Transform3d robotToCamera1 =
      new Transform3d(0.265, -0.244, 0.220, new Rotation3d(0, Math.PI / 3, -Math.PI / 2));
  public static Transform3d robotToCamera2 = new Transform3d();

  public static double maxAmbiguity = 0.3;
  public static double maxZError = 0.75;

  public static double linearStdDevBaseline = 0.02;
  public static double angularStdDevBaseline = 0.06;

  public static double[] cameraStdDevFactors = new double[] {
    1.0, // Camera 0
    1.0, // Camera 1
    1.0 // Camera 2
  };

  public static double linearStdDevMegatag2Factor = 0.5;
  public static double angularStdDevMegatag2Factor = Double.POSITIVE_INFINITY;
}
