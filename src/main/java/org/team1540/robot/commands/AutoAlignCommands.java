package org.team1540.robot.commands;

import static org.team1540.robot.subsystems.Drivetrain.DrivetrainConstants.DRIVEBASE_RADIUS;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.*;
import java.util.function.Function;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.FieldConstants;
import org.team1540.robot.subsystems.Drivetrain.Drivetrain;
import org.team1540.robot.util.AllianceFlipUtil;
import org.team1540.robot.util.LoggedTunableNumber;
import org.team1540.robot.util.RobotState;

public class AutoAlignCommands {
    public static double APRILTAG_TO_CONE_CENTER_DISTANCE = Units.inchesToMeters(7.5);

    public static ArrayList<ScoringTagLocation> scoringTagLocations = new ArrayList<>(List.of(
            new ScoringTagLocation(1),
            new ScoringTagLocation(2),
            new ScoringTagLocation(3),
            new ScoringTagLocation(4),
            new ScoringTagLocation(5),
            new ScoringTagLocation(6),
            new ScoringTagLocation(7),
            new ScoringTagLocation(8)));

    public static class ScoringTagLocation {
        // distance from apriltag location of desired scoring pose
        private final double SCORING_OFFSET_VALUE = Units.inchesToMeters(19);

        public final int tagID;
        private final Optional<Pose3d> tagPose3d;
        public Pose2d scoringPose;
        Transform2d scoringOffset;
        public String side;
        public Pose2d coneCenter;

        public Function<Pose2d, Boolean> isOnTagSide = robotPose -> false;

        public ScoringTagLocation(int tagID) {
            this.tagID = tagID;
            this.tagPose3d = FieldConstants.aprilTagLayout.getTagPose(tagID);
            // sets direction
            if (tagID == 1 || tagID == 2 || tagID == 8) {
                scoringOffset = new Transform2d(SCORING_OFFSET_VALUE, 0, Rotation2d.k180deg);
                side = "blue";
                isOnTagSide = (robotPose) -> robotPose.getX() > scoringPose.getX();
                coneCenter = tagPose3d
                        .get()
                        .toPose2d()
                        .transformBy(new Transform2d(-1 * APRILTAG_TO_CONE_CENTER_DISTANCE, 0, Rotation2d.kZero));
            }
            if (tagID == 3) {
                scoringOffset = new Transform2d(0, -1 * SCORING_OFFSET_VALUE, Rotation2d.kCCW_90deg);
                side = "top";
                isOnTagSide = (robotPose) -> robotPose.getY() < scoringPose.getY();
                coneCenter = tagPose3d
                        .get()
                        .toPose2d()
                        .transformBy(new Transform2d(0, APRILTAG_TO_CONE_CENTER_DISTANCE, Rotation2d.kZero));
            }
            if (tagID == 7) {
                scoringOffset = new Transform2d(0, SCORING_OFFSET_VALUE, Rotation2d.kCW_90deg);
                side = "bottom";
                isOnTagSide = (robotPose) -> robotPose.getY() > scoringPose.getY();
                coneCenter = tagPose3d
                        .get()
                        .toPose2d()
                        .transformBy(new Transform2d(0, -1 * APRILTAG_TO_CONE_CENTER_DISTANCE, Rotation2d.kZero));
            }
            if (tagID == 4 || tagID == 5 || tagID == 6) {
                scoringOffset = new Transform2d(-1 * SCORING_OFFSET_VALUE, 0, Rotation2d.kZero);
                side = "red";
                isOnTagSide = (robotPose) -> robotPose.getX() < scoringPose.getX();
                coneCenter = tagPose3d
                        .get()
                        .toPose2d()
                        .transformBy(new Transform2d(APRILTAG_TO_CONE_CENTER_DISTANCE, 0, Rotation2d.kZero));
            }

            if (tagPose3d.isEmpty()) {
                DriverStation.reportWarning("Scoring Tag " + tagID + " not found on AprilTag map", false);
            } else {
                scoringPose = tagPose3d.get().toPose2d().transformBy(scoringOffset);
            }
        }
    }

    public static final LoggedTunableNumber driveAlignTolerance =
            new LoggedTunableNumber("AutoAlign/DriveTolerance", 0.1);

    private static final LoggedTunableNumber stationAvoidanceLookaheadDeg =
            new LoggedTunableNumber("AutoAlign/StationAvoidanceLookaheadDeg", 10);
    public static final LoggedTunableNumber stationAvoidanceRadiusMeters = new LoggedTunableNumber(
            "AutoAlign/targetAvoidanceRadiusMetrs",
            APRILTAG_TO_CONE_CENTER_DISTANCE * Math.pow(2, 1 / 2) + DRIVEBASE_RADIUS + 0.2);

    private boolean doesntHitStation(Pose2d robotPose, ScoringTagLocation tag) {
        double distanceToCone = robotPose.getTranslation().getDistance(tag.coneCenter.getTranslation())
                - DRIVEBASE_RADIUS * Math.pow(2, 0.5);
        if (distanceToCone > APRILTAG_TO_CONE_CENTER_DISTANCE * Math.pow(2, 0.5) + 0.2) return true;
        return false;
    }

    private double distanceToStation(Pose2d robotPose, ScoringTagLocation tag) {
        return robotPose.getTranslation().getDistance(tag.coneCenter.getTranslation())
                - DRIVEBASE_RADIUS * Math.pow(2, 0.5)
                - APRILTAG_TO_CONE_CENTER_DISTANCE * Math.pow(2, 0.5);
    }

    private static Pose2d getAlignDriveTarget(Pose2d robotPose, ScoringTagLocation tag) {
        double DESIRED_DISTANCE_FROM_CONE = 0.5;

        if (tag.isOnTagSide.apply(robotPose)) {
            //            Rotation2d angle = robotPose
            //                    .getTranslation()
            //                    .minus(tag.coneCenter.getTranslation())
            //                    .getAngle();
            //            Translation2d position = tag.coneCenter
            //                    .transformBy(new Transform2d(
            //                            angle.getCos() * DESIRED_DISTANCE_FROM_CONE,
            //                            angle.getSin() * DESIRED_DISTANCE_FROM_CONE,
            //                            Rotation2d.kZero))
            //                    .getTranslation();

            return new Pose2d(
                    tag.coneCenter
                            .transformBy(new Transform2d(stationAvoidanceRadiusMeters.get(), 0.0, Rotation2d.kZero))
                            .getTranslation()
                            .rotateAround(
                                    tag.coneCenter.getTranslation(),
                                    tag.coneCenter.relativeTo(robotPose).getRotation()),
                    robotPose.getRotation());
        }

        if (robotPose.getTranslation().getDistance(tag.coneCenter.getTranslation())
                > stationAvoidanceRadiusMeters.getAsDouble()) {
            return new Pose2d(
                    tag.coneCenter
                            .transformBy(new Transform2d(stationAvoidanceRadiusMeters.get(), 0.0, Rotation2d.kZero))
                            .getTranslation()
                            .rotateAround(
                                    tag.coneCenter.getTranslation(),
                                    tag.coneCenter.relativeTo(robotPose).getRotation()),
                    robotPose.getRotation());
        }

        Rotation2d lookahead = Rotation2d.fromDegrees(stationAvoidanceLookaheadDeg.getAsDouble());

        Pose2d waypointCCW = new Pose2d(
                tag.coneCenter
                        .transformBy(new Transform2d(stationAvoidanceRadiusMeters.get(), 0.0, Rotation2d.kZero))
                        .getTranslation()
                        .rotateAround(tag.coneCenter.getTranslation(), lookahead),
                robotPose.getRotation());

        Pose2d waypointCW = new Pose2d(
                tag.coneCenter
                        .transformBy(new Transform2d(stationAvoidanceRadiusMeters.get(), 0.0, Rotation2d.kZero))
                        .getTranslation()
                        .rotateAround(tag.coneCenter.getTranslation(), lookahead.unaryMinus()),
                robotPose.getRotation());

        return tag.scoringPose.nearest(Set.of(waypointCW, waypointCCW));
    }

    public static final double CONE_WIDTH_INCHES = 10.5;
    public static final double MINI_FIELD_LENGTH_INCHES = 120;
    public static final double MINI_FIELD_WIDTH_INCHES = 96;

    private static Pose2d corner1 = new Pose2d(
            FieldConstants.aprilTagLayout.getFieldLength() / 2
                    - Units.inchesToMeters(MINI_FIELD_LENGTH_INCHES / 2 + CONE_WIDTH_INCHES / 2),
            FieldConstants.aprilTagLayout.getFieldWidth() / 2
                    - Units.inchesToMeters(MINI_FIELD_WIDTH_INCHES / 2 + CONE_WIDTH_INCHES / 2),
            Rotation2d.kZero); // top left corner from field layout, faces right
    private static Pose2d corner2 = corner1.transformBy(new Transform2d(
            0,
            -1 * Units.inchesToMeters(MINI_FIELD_WIDTH_INCHES + CONE_WIDTH_INCHES),
            Rotation2d.kCCW_90deg)); // bottom left corner, faces up
    private static Pose2d corner3 = corner2.transformBy(new Transform2d(
            Units.inchesToMeters(MINI_FIELD_LENGTH_INCHES + CONE_WIDTH_INCHES),
            0,
            Rotation2d.kCCW_90deg)); // bottom right corner, faces left
    private static Pose2d corner4 = corner3.transformBy(new Transform2d(
            0, Units.inchesToMeters(MINI_FIELD_WIDTH_INCHES + CONE_WIDTH_INCHES), Rotation2d.kCCW_90deg));

    private static Pose2d getPickupDriveTarget(Pose2d robotPose) {
        ArrayList<Pose2d> pickupPoses = new ArrayList<>();
        ArrayList<Pose2d> corners = new ArrayList<>(List.of(corner1, corner2, corner3, corner4));

        int NUMBER_OF_CONES;
        for (Pose2d pose : corners) {
            AllianceFlipUtil.apply(pose);
        }

        ArrayList<Pose2d> midpointPoses = new ArrayList<>(List.of(
                corner1.interpolate(corner2, 0.5),
                corner2.interpolate(corner3, 0.5),
                corner3.interpolate(corner4, 0.5),
                corner4.interpolate(corner1, 0.5)));
        Pose2d nearestSideMidpoint = robotPose.nearest(midpointPoses);

        Pose2d nearestSideCorner = corners.get(midpointPoses.indexOf(nearestSideMidpoint));

        if (nearestSideMidpoint.equals(midpointPoses.get(0)) || nearestSideMidpoint.equals(midpointPoses.get(2))) {
            NUMBER_OF_CONES = 11;
        } else {
            NUMBER_OF_CONES = 13;
        }

        Rotation2d direction = nearestSideMidpoint
                .getTranslation()
                .minus(nearestSideCorner.getTranslation())
                .getAngle()
                .minus(nearestSideCorner.getRotation());

        if (nearestSideCorner.equals(corner1) || nearestSideCorner.equals(corner2)) {
            for (int i = 0; i <= NUMBER_OF_CONES; i += 2) {
                pickupPoses.add(nearestSideCorner.transformBy(new Transform2d(
                        new Translation2d(i * Units.inchesToMeters(CONE_WIDTH_INCHES), direction), Rotation2d.kZero)));
            }
        } else {
            for (int i = 1; i <= NUMBER_OF_CONES; i += 2) {
                pickupPoses.add(nearestSideCorner.transformBy(new Transform2d(
                        new Translation2d(i * Units.inchesToMeters(CONE_WIDTH_INCHES), direction), Rotation2d.kZero)));
            }
        }
        return robotPose.nearest(pickupPoses);
    }

    public static Command alignToScorePose(Drivetrain drivetrain) {
        //        return drivetrain.driveToPoseCommand(
        //                () -> {
        //                    Pose2d poseEstimate = RobotState.getInstance().getPoseWhileAligning(tag);
        //                    Pose2d target = getAlignDriveTarget(poseEstimate, tag);
        //                    Logger.recordOutput("AutoAlign/DriveTarget", target);
        //                    return target;
        //                },
        //                () -> RobotState.getInstance().getEstimatedPose());
        return drivetrain.driveToPoseCommand(
                () -> {
                    Pose2d robotPose = RobotState.getInstance().getEstimatedPose();

                    ScoringTagLocation closestTag = null;
                    double closestDistance = 100;

                    for (ScoringTagLocation tag : scoringTagLocations) {
                        double distance = tag.scoringPose.getTranslation().getDistance(robotPose.getTranslation());

                        System.out.println("Tag " + tag.tagID + ": " + distance);

                        if (distance < closestDistance) {
                            closestDistance = distance;
                            closestTag = tag;
                        }
                    }

                    Logger.recordOutput("AutoScore/RobotPose", robotPose);
                    Logger.recordOutput("AutoScore/ClosestPose", closestTag.scoringPose);
                    Logger.recordOutput(
                            "AutoScore/Distance",
                            robotPose.getTranslation().getDistance(closestTag.scoringPose.getTranslation()));

                    Logger.recordOutput("AutoAlign/SelectedTagID", closestTag.tagID);
                    Logger.recordOutput("AutoAlign/DriveTarget", closestTag.scoringPose);
                    Logger.recordOutput("AutoAlign/GoalPosition1", scoringTagLocations.get(0).scoringPose);
                    Logger.recordOutput("AutoAlign/GoalPosition2", scoringTagLocations.get(1).scoringPose);
                    Logger.recordOutput("AutoAlign/GoalPositions3", scoringTagLocations.get(2).scoringPose);
                    Logger.recordOutput("AutoAlign/GoalPosition4", scoringTagLocations.get(3).scoringPose);
                    Logger.recordOutput("AutoAlign/GoalPosition5", scoringTagLocations.get(4).scoringPose);
                    Logger.recordOutput("AutoAlign/GoalPosition6", scoringTagLocations.get(5).scoringPose);
                    Logger.recordOutput("AutoAlign/Origin", new Pose2d(0, 0, Rotation2d.kZero));

                    System.out.println("Selected tag: " + closestTag.tagID);
                    System.out.println("Robot pose: " + robotPose);

                    return closestTag.scoringPose;
                },
                () -> RobotState.getInstance().getEstimatedPose());
    }

    public static Command alignToPickupPose(Drivetrain drivetrain) {
        return drivetrain.driveToPoseCommand(
                () -> {
                    Pose2d poseEstimate = RobotState.getInstance().getEstimatedPose();
                    Pose2d target = getPickupDriveTarget(poseEstimate);
                    Logger.recordOutput("AutoAlign/DriveTarget", target);
                    return target;
                },
                () -> RobotState.getInstance().getEstimatedPose());
    }
}
