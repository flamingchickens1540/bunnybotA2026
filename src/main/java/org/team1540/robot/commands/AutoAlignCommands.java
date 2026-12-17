package org.team1540.robot.commands;

import static org.team1540.robot.subsystems.Drivetrain.DrivetrainConstants.DRIVEBASE_RADIUS;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.*;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.FieldConstants;
import org.team1540.robot.RobotState;
import org.team1540.robot.subsystems.Drivetrain.Drivetrain;
import org.team1540.robot.util.AllianceFlipUtil;
import org.team1540.robot.util.LoggedTunableNumber;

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
        private final double SCORING_OFFSET_VALUE = Units.inchesToMeters(25);

        public final int tagID;
        private final Optional<Pose3d> tagPose3d;
        public Pose2d scoringPose;
        Transform2d scoringOffset;
        public String side;
        public Pose2d coneCenter;

        public boolean isOnTagSide(Pose2d robotPose) {
            if (robotPose
                            .relativeTo(tagPose3d.get().toPose2d())
                            .getTranslation()
                            .getX()
                    > 0) {
                Logger.recordOutput("AutoAlign/isOnTagSide", true);
                return true;
            }
            Logger.recordOutput("AutoAlign/isOnTagSide", false);
            return false;
        }

        public ScoringTagLocation(int tagID) {
            this.tagID = tagID;
            this.tagPose3d = FieldConstants.aprilTagLayout.getTagPose(tagID);
            // sets direction
            if (tagID == 1 || tagID == 2 || tagID == 8) {
                side = "blue";
            }
            if (tagID == 3) {
                side = "top";
            }
            if (tagID == 7) {
                side = "bottom";
            }
            if (tagID == 4 || tagID == 5 || tagID == 6) {
                side = "red";
            }

            scoringOffset = new Transform2d(SCORING_OFFSET_VALUE, 0, Rotation2d.k180deg);

            scoringPose = tagPose3d.get().toPose2d().transformBy(scoringOffset);

            coneCenter = tagPose3d
                    .get()
                    .toPose2d()
                    .transformBy(new Transform2d(-APRILTAG_TO_CONE_CENTER_DISTANCE, 0, Rotation2d.kZero));

            if (tagPose3d.isEmpty()) {
                DriverStation.reportWarning("Scoring Tag " + tagID + " not found on AprilTag map", false);
            } else {
                scoringPose = tagPose3d.get().toPose2d().transformBy(scoringOffset);
            }
        }
    }

    public static final LoggedTunableNumber driveAlignTolerance =
            new LoggedTunableNumber("AutoAlign/DriveTolerance", 0.08);

    private static final LoggedTunableNumber stationAvoidanceLookaheadDeg =
            new LoggedTunableNumber("AutoAlign/StationAvoidanceLookaheadDeg", 20);
    public static final LoggedTunableNumber stationAvoidanceRadiusMeters = new LoggedTunableNumber(
            "AutoAlign/targetAvoidanceRadiusMetrs",
            APRILTAG_TO_CONE_CENTER_DISTANCE * Math.sqrt(2) + DRIVEBASE_RADIUS + 0.2);

    private boolean doesntHitStation(Pose2d robotPose, ScoringTagLocation tag) {
        double distanceToCone = robotPose.getTranslation().getDistance(tag.coneCenter.getTranslation())
                - DRIVEBASE_RADIUS * Math.sqrt(2);
        if (distanceToCone > APRILTAG_TO_CONE_CENTER_DISTANCE * Math.sqrt(2) + 0.2) return true;
        return false;
    }

    private double distanceToStation(Pose2d robotPose, ScoringTagLocation tag) {
        return robotPose.getTranslation().getDistance(tag.coneCenter.getTranslation())
                - DRIVEBASE_RADIUS * Math.sqrt(2)
                - APRILTAG_TO_CONE_CENTER_DISTANCE * Math.sqrt(2);
    }

    private static Pose2d getAlignDriveTarget(Pose2d robotPose, ScoringTagLocation tag) {
        if (tag.isOnTagSide(robotPose)) {
            return tag.scoringPose;

            //            return new Pose2d(
            //                    tag.coneCenter
            //                            .transformBy(new Transform2d(stationAvoidanceRadiusMeters.get(), 0.0,
            // Rotation2d.kZero))
            //                            .getTranslation()
            //                            .rotateAround(
            //                                    tag.coneCenter.getTranslation(),
            //                                    tag.coneCenter.relativeTo(robotPose).getRotation()),
            //                    robotPose.getRotation());
        }

        if (robotPose.getTranslation().getDistance(tag.coneCenter.getTranslation())
                > stationAvoidanceRadiusMeters.getAsDouble() + 0.05) {
            Logger.recordOutput("AutoAlign/outsideToleranceZone", true);
            return new Pose2d(
                    tag.coneCenter
                            .transformBy(new Transform2d(stationAvoidanceRadiusMeters.get(), 0.0, Rotation2d.kZero))
                            .getTranslation()
                            .rotateAround(
                                    tag.coneCenter.getTranslation(),
                                    tag.coneCenter.relativeTo(robotPose).getRotation()),
                    robotPose.getRotation());
        }
        Logger.recordOutput("AutoAlign/outsideToleranceZone", false);

        Rotation2d lookahead = Rotation2d.fromDegrees(stationAvoidanceLookaheadDeg.getAsDouble());

        if (robotPose.relativeTo(tag.coneCenter).getRotation().getSin() > 0) {
            lookahead = lookahead.unaryMinus();
        }

        Pose2d nextPoint = new Pose2d(
                tag.coneCenter
                        .transformBy(new Transform2d(stationAvoidanceRadiusMeters.get(), 0.0, Rotation2d.kZero))
                        .getTranslation()
                        .rotateAround(
                                tag.coneCenter.getTranslation(),
                                robotPose
                                        .relativeTo(tag.coneCenter)
                                        .getRotation()
                                        .plus(lookahead)),
                robotPose.getRotation());

        return nextPoint;
    }

    public static final double CONE_WIDTH_INCHES = 10.5;
    public static final double MINI_FIELD_LENGTH_INCHES = 120;
    public static final double MINI_FIELD_WIDTH_INCHES = 96;
    // Bottom left, facing up
    private static Pose2d corner1 = new Pose2d(
            FieldConstants.aprilTagLayout.getFieldLength() / 2
                    + Units.inchesToMeters(MINI_FIELD_WIDTH_INCHES / 2 + 1.5 * CONE_WIDTH_INCHES)
                    + DRIVEBASE_RADIUS,
            FieldConstants.aprilTagLayout.getFieldWidth() / 2
                    - Units.inchesToMeters(MINI_FIELD_LENGTH_INCHES / 2 + 0.75 * CONE_WIDTH_INCHES),
            Rotation2d.k180deg);

    // Bottom right, facing left
    private static Pose2d corner2 = new Pose2d(
            FieldConstants.aprilTagLayout.getFieldLength() / 2
                    + Units.inchesToMeters(MINI_FIELD_WIDTH_INCHES / 2 + 0.75 * CONE_WIDTH_INCHES),
            FieldConstants.aprilTagLayout.getFieldWidth() / 2
                    + Units.inchesToMeters(MINI_FIELD_LENGTH_INCHES / 2 + CONE_WIDTH_INCHES)
                    + DRIVEBASE_RADIUS,
            Rotation2d.kCW_90deg);

    // Top right, facing down
    private static Pose2d corner3 = new Pose2d(
            FieldConstants.aprilTagLayout.getFieldLength() / 2
                    - Units.inchesToMeters(MINI_FIELD_WIDTH_INCHES / 2 + CONE_WIDTH_INCHES)
                    - DRIVEBASE_RADIUS,
            FieldConstants.aprilTagLayout.getFieldWidth() / 2
                    + Units.inchesToMeters(MINI_FIELD_LENGTH_INCHES / 2 + CONE_WIDTH_INCHES * 0.25),
            Rotation2d.kZero);

    // Top left, facing right
    private static Pose2d corner4 = new Pose2d(
            FieldConstants.aprilTagLayout.getFieldLength() / 2
                    - Units.inchesToMeters(MINI_FIELD_WIDTH_INCHES / 2 + 0.25 * CONE_WIDTH_INCHES),
            FieldConstants.aprilTagLayout.getFieldWidth() / 2
                    - Units.inchesToMeters(MINI_FIELD_LENGTH_INCHES / 2 + 1.5 * CONE_WIDTH_INCHES)
                    - DRIVEBASE_RADIUS,
            Rotation2d.kCCW_90deg);

    private static Pose2d getPickupDriveTarget(Pose2d robotPose) {

        ArrayList<Pose2d> pickupPoses = new ArrayList<>();

        ArrayList<Pose2d> corners = new ArrayList<>(List.of(corner1, corner2, corner3, corner4));

        corner1 = AllianceFlipUtil.apply(corner1);
        corner2 = AllianceFlipUtil.apply(corner2);
        corner3 = AllianceFlipUtil.apply(corner3);
        corner4 = AllianceFlipUtil.apply(corner4);

        for (int side = 0; side < corners.size(); side++) {
            Pose2d corner = corners.get(side);

            int NUMBER_OF_CONES;

            if (side == 0 || side == 2) {
                NUMBER_OF_CONES = 13;
            } else {
                NUMBER_OF_CONES = 11;
            }

            int start = (side == 1 || side == 2) ? 0 : 1;

            for (int i = start; i < NUMBER_OF_CONES; i += 2) {
                double offset = 0;
                if (i > 5 || NUMBER_OF_CONES == 13) {
                    offset = Units.inchesToMeters(CONE_WIDTH_INCHES * 0.5);
                }
                pickupPoses.add(corner.transformBy(
                        new Transform2d(0, -i * Units.inchesToMeters(CONE_WIDTH_INCHES) + offset, Rotation2d.kZero)));
            }
        }

        Logger.recordOutput("AutoAlign/AllPickupPoses", pickupPoses.toArray(Pose2d[]::new));

        Pose2d target = robotPose.nearest(pickupPoses);

        Logger.recordOutput("AutoAlign/PickupTarget", target);

        return target;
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
                    Logger.recordOutput("AutoAlign/GoalPosition7", scoringTagLocations.get(6).scoringPose);
                    System.out.println("Selected tag: " + closestTag.tagID);
                    System.out.println("Robot pose: " + robotPose);

                    Logger.recordOutput(
                            "AutoAlign/visionEstimatePose",
                            RobotState.getInstance().getPoseWhileAligning(closestTag));
                    Logger.recordOutput(
                            "AutoAlign/robotPose ", RobotState.getInstance().getEstimatedPose());
                    ;
                    Logger.recordOutput(
                            "AutoAlign/GoalPosition",
                            getAlignDriveTarget(RobotState.getInstance().getPoseWhileAligning(closestTag), closestTag));

                    return getAlignDriveTarget(RobotState.getInstance().getPoseWhileAligning(closestTag), closestTag);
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
