// Copyright (c) 2025-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.constants;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Filesystem;
import java.io.IOException;
import java.nio.file.Path;
import lombok.Getter;
import lombok.RequiredArgsConstructor;

/**
 * Contains information for location of field element and other useful reference points.
 *
 * <p>NOTE: All constants are defined relative to the field coordinate system, and from the
 * perspective of the blue alliance station
 */
public class FieldConstants {
  //   public static final FieldType fieldType = FieldType.WELDED;

  // AprilTag related constants
  public static final AprilTagFieldLayout aprilTagLayout;

  static {
    try {
      Path p =
          Constants.disableHAL
              ? Path.of("src", "main", "deploy", "apriltags", "2026-stellar.json")
              : Path.of(
                  Filesystem.getDeployDirectory().getPath(), "apriltags", "2026-stellar.json");
      aprilTagLayout = new AprilTagFieldLayout(p);
    } catch (IOException e) {
      throw new RuntimeException(e);
    }
  }

  // TODO: Fix these maybe? Idk how important they are for sim
  public static final int aprilTagCount = aprilTagLayout.getTags().size();
  public static final double aprilTagWidth = Units.inchesToMeters(6.5);
  // Field dimensions
  public static final double fieldLength = Meters.convertFrom(690.875, Inches);
  public static final double fieldWidth = Meters.convertFrom(317, Inches);

  /** Relevant vertical lines on field */

  // DEFAULT BLUE, CAN BE FLIPPED TO RED
  public static class LinesVertical {
    public static final double center = fieldLength / 2.0;
    public static final double starting = 0;
    public static final double reactorOuterEdge = aprilTagLayout.getTagPose(103).get().getX();
    public static final double reactorInnerEdge = aprilTagLayout.getTagPose(101).get().getX();
    public static final double L1_1 = reactorOuterEdge + Units.inchesToMeters(26.194640);
    public static final double L1_2 = L1_1 + Units.inchesToMeters(22.902680);
    public static final double L1_3 = L1_2 + Units.inchesToMeters(22.902680);
    public static final double L1_4 = L1_3 + Units.inchesToMeters(22.902680);
    public static final double L1_5 = L1_4 + Units.inchesToMeters(22.902680);
    public static final double[] verticalReactorL1 = {L1_1, L1_2, L1_3, L1_4, L1_5};

    //     public static final double hubCenter =
    //         AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(26).get().getX() + Hub.width /
    // 2.0;
    //     public static final double neutralZoneNear = center - Units.inchesToMeters(120);
    //     public static final double neutralZoneFar = center + Units.inchesToMeters(120);
    //     public static final double oppHubCenter =
    //         AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(4).get().getX() + Hub.width / 2.0;
    //     public static final double oppAllianceZone =
    //         AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(10).get().getX();
  }

  /**
   * Officially defined and relevant horizontal lines found on the field (defined by Y-axis offset)
   *
   * <p>NOTE: The field element start and end are always left to right from the perspective of the
   * alliance station
   */
  public static class LinesHorizontal {

    public static final double center = fieldWidth / 2.0;

    public static final double reactorLeftEdge = aprilTagLayout.getTagPose(102).get().getY();
    public static final double L1_1 = reactorLeftEdge - Units.inchesToMeters(26.194640);
    public static final double L1_2 = L1_1 - Units.inchesToMeters(22.902680);
    public static final double L1_3 = L1_2 - Units.inchesToMeters(22.902680);
    public static final double L1_4 = L1_3 - Units.inchesToMeters(22.902680);
    public static final double L1_5 = L1_4 - Units.inchesToMeters(22.902680);
    public static final double[] horizontalReactorL1 = {L1_1, L1_2, L1_3, L1_4, L1_5};
    public static final double reactorRightEdge = aprilTagLayout.getTagPose(100).get().getY();
  }

  /** Hub related constants */
  //   public static class Hub {

  //     // Dimensions
  //     public static final double width = Units.inchesToMeters(47.0);
  //     public static final double height =
  //         Units.inchesToMeters(72.0); // includes the catcher at the top
  //     public static final double innerWidth = Units.inchesToMeters(41.7);
  //     public static final double innerHeight = Units.inchesToMeters(56.5);

  //     // Relevant reference points on alliance side
  //     public static final Translation3d topCenterPoint =
  //         new Translation3d(
  //             AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(26).get().getX() + width / 2.0,
  //             fieldWidth / 2.0,
  //             height);
  //     public static final Translation3d innerCenterPoint =
  //         new Translation3d(
  //             AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(26).get().getX() + width / 2.0,
  //             fieldWidth / 2.0,
  //             innerHeight);

  //     public static final Translation2d innerCenterPoint2d =
  //         new Translation2d(
  //             AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(26).get().getX() + width / 2.0,
  //             fieldWidth / 2.0);

  //     public static final Translation2d nearLeftCorner =
  //         new Translation2d(topCenterPoint.getX() - width / 2.0, fieldWidth / 2.0 + width / 2.0);
  //     public static final Translation2d nearRightCorner =
  //         new Translation2d(topCenterPoint.getX() - width / 2.0, fieldWidth / 2.0 - width / 2.0);
  //     public static final Translation2d farLeftCorner =
  //         new Translation2d(topCenterPoint.getX() + width / 2.0, fieldWidth / 2.0 + width / 2.0);
  //     public static final Translation2d farRightCorner =
  //         new Translation2d(topCenterPoint.getX() + width / 2.0, fieldWidth / 2.0 - width / 2.0);

  //     // Relevant reference points on the opposite side
  //     public static final Translation3d oppTopCenterPoint =
  //         new Translation3d(
  //             AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(4).get().getX() + width / 2.0,
  //             fieldWidth / 2.0,
  //             height);
  //     public static final Translation2d oppNearLeftCorner =
  //         new Translation2d(oppTopCenterPoint.getX() - width / 2.0, fieldWidth / 2.0 + width /
  // 2.0);
  //     public static final Translation2d oppNearRightCorner =
  //         new Translation2d(oppTopCenterPoint.getX() - width / 2.0, fieldWidth / 2.0 - width /
  // 2.0);
  //     public static final Translation2d oppFarLeftCorner =
  //         new Translation2d(oppTopCenterPoint.getX() + width / 2.0, fieldWidth / 2.0 + width /
  // 2.0);
  //     public static final Translation2d oppFarRightCorner =
  //         new Translation2d(oppTopCenterPoint.getX() + width / 2.0, fieldWidth / 2.0 - width /
  // 2.0);

  //     // Hub faces
  //     public static final Pose2d nearFace =
  //         AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(26).get().toPose2d();
  //     public static final Pose2d farFace =
  //         AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(20).get().toPose2d();
  //     public static final Pose2d rightFace =
  //         AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(18).get().toPose2d();
  //     public static final Pose2d leftFace =
  //         AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(21).get().toPose2d();
  //   }

  @RequiredArgsConstructor
  public enum FieldType {
    ANDYMARK("andymark"),
    WELDED("welded");

    @Getter private final String jsonFolder;
  }
}
