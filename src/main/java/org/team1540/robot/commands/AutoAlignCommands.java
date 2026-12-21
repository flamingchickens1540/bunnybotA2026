package org.team1540.robot.commands;

import static org.team1540.robot.subsystems.Drivetrain.DrivetrainConstants.DRIVEBASE_RADIUS;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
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
        private final double SCORING_OFFSET_VALUE = Units.inchesToMeters(14);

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

            if (tagPose3d.isEmpty()) {
                DriverStation.reportWarning("Scoring Tag " + tagID + " not found on AprilTag map", false);
            } else {
                Pose2d tagPose = tagPose3d.get().toPose2d();
                coneCenter =
                        tagPose.transformBy(new Transform2d(-APRILTAG_TO_CONE_CENTER_DISTANCE, 0, Rotation2d.kZero));
                scoringPose = tagPose.transformBy(scoringOffset);
            }
        }
    }

    public static final LoggedTunableNumber driveAlignTolerance =
            new LoggedTunableNumber("AutoAlign/DriveTolerance", 0.08);

    private static final LoggedTunableNumber stationAvoidanceLookaheadDeg =
            new LoggedTunableNumber("AutoAlign/StationAvoidanceLookaheadDeg", 20);
    // How far off straight-out-from-the-tag (seen from the cone) the robot can be and still drive straight in
    private static final LoggedTunableNumber straightApproachMaxAngleDeg =
            new LoggedTunableNumber("AutoAlign/StraightApproachMaxAngleDeg", 50);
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

    static Pose2d getAlignDriveTarget(Pose2d robotPose, ScoringTagLocation tag) {
        // bearing = which direction the robot is from the cone, in the cone's frame (0 = straight out the tag's face).
        // This has to come from the robot's position; the robot's heading says nothing about where it is.
        Rotation2d bearing =
                robotPose.relativeTo(tag.coneCenter).getTranslation().getAngle();

        // Well in front of the tag nothing is in the way, so drive straight to the scoring pose. Just being in front
        // of the tag's plane isn't enough: coming in from far off to the side, the straight line swings the robot's
        // corner into the front corner of the station.
        boolean straightApproach =
                tag.isOnTagSide(robotPose) && Math.abs(bearing.getDegrees()) < straightApproachMaxAngleDeg.get();
        Logger.recordOutput("AutoAlign/StraightApproach", straightApproach);
        if (straightApproach) {
            return tag.scoringPose;
        }

        // Behind or beside the station: go around it on a circle centered on the cone.
        double radius = stationAvoidanceRadiusMeters.get();
        Logger.recordOutput(
                "AutoAlign/outsideToleranceZone",
                robotPose.getTranslation().getDistance(tag.coneCenter.getTranslation()) > radius + 0.05);

        // Aim a bit further around the circle than where the robot is, toward the tag's face. Always aiming ahead
        // keeps the waypoint at least radius * sin(lookahead) away. Aiming at the nearest point on the circle
        // instead could put it inside the controller's stop tolerance, and the robot would sit there forever.
        Rotation2d lookahead = Rotation2d.fromDegrees(stationAvoidanceLookaheadDeg.get());
        Rotation2d waypointBearing = bearing.getSin() > 0 ? bearing.minus(lookahead) : bearing.plus(lookahead);

        Translation2d waypoint = tag.coneCenter
                .transformBy(new Transform2d(new Translation2d(radius, waypointBearing), Rotation2d.kZero))
                .getTranslation();
        // Turn toward the scoring heading on the way around, so the robot is already facing the tag when it gets
        // to the front instead of stopping there to spin
        return new Pose2d(waypoint, tag.scoringPose.getRotation());
    }

    public static final double CONE_WIDTH_INCHES = 10.5;
    public static final double MINI_FIELD_LENGTH_INCHES = 120;
    public static final double MINI_FIELD_WIDTH_INCHES = 96;
    // Bottom left, facing up
    private static final Pose2d corner1 = new Pose2d(
            FieldConstants.aprilTagLayout.getFieldLength() / 2
                    + Units.inchesToMeters(MINI_FIELD_WIDTH_INCHES / 2 + 1.5 * CONE_WIDTH_INCHES)
                    + DRIVEBASE_RADIUS,
            FieldConstants.aprilTagLayout.getFieldWidth() / 2
                    - Units.inchesToMeters(MINI_FIELD_LENGTH_INCHES / 2 + 0.75 * CONE_WIDTH_INCHES),
            Rotation2d.k180deg);

    // Bottom right, facing left
    private static final Pose2d corner2 = new Pose2d(
            FieldConstants.aprilTagLayout.getFieldLength() / 2
                    + Units.inchesToMeters(MINI_FIELD_WIDTH_INCHES / 2 + 0.75 * CONE_WIDTH_INCHES),
            FieldConstants.aprilTagLayout.getFieldWidth() / 2
                    + Units.inchesToMeters(MINI_FIELD_LENGTH_INCHES / 2 + CONE_WIDTH_INCHES)
                    + DRIVEBASE_RADIUS,
            Rotation2d.kCW_90deg);

    // Top right, facing down
    private static final Pose2d corner3 = new Pose2d(
            FieldConstants.aprilTagLayout.getFieldLength() / 2
                    - Units.inchesToMeters(MINI_FIELD_WIDTH_INCHES / 2 + CONE_WIDTH_INCHES)
                    - DRIVEBASE_RADIUS,
            FieldConstants.aprilTagLayout.getFieldWidth() / 2
                    + Units.inchesToMeters(MINI_FIELD_LENGTH_INCHES / 2 + CONE_WIDTH_INCHES * 0.25),
            Rotation2d.kZero);

    // Top left, facing right
    private static final Pose2d corner4 = new Pose2d(
            FieldConstants.aprilTagLayout.getFieldLength() / 2
                    - Units.inchesToMeters(MINI_FIELD_WIDTH_INCHES / 2 + 0.25 * CONE_WIDTH_INCHES),
            FieldConstants.aprilTagLayout.getFieldWidth() / 2
                    - Units.inchesToMeters(MINI_FIELD_LENGTH_INCHES / 2 + 1.5 * CONE_WIDTH_INCHES)
                    - DRIVEBASE_RADIUS,
            Rotation2d.kCCW_90deg);

    private static Pose2d getPickupDriveTarget(Pose2d robotPose) {

        ArrayList<Pose2d> pickupPoses = new ArrayList<>();

        ArrayList<Pose2d> corners = new ArrayList<>(List.of(
                AllianceFlipUtil.apply(corner1),
                AllianceFlipUtil.apply(corner2),
                AllianceFlipUtil.apply(corner3),
                AllianceFlipUtil.apply(corner4)));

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

    private static final LoggedTunableNumber scoreRotationToleranceDeg =
            new LoggedTunableNumber("AutoAlign/ScoreRotationToleranceDeg", 1.0);

    private static ScoringTagLocation getClosestScoringTag(Pose2d robotPose) {
        ScoringTagLocation closestTag = null;
        double closestDistance = Double.POSITIVE_INFINITY;
        for (ScoringTagLocation tag : scoringTagLocations) {
            if (tag.scoringPose == null) continue;
            double distance = tag.scoringPose.getTranslation().getDistance(robotPose.getTranslation());
            if (distance < closestDistance) {
                closestDistance = distance;
                closestTag = tag;
            }
        }
        return closestTag;
    }

    private static boolean atScoringPose(Pose2d robotPose, ScoringTagLocation tag) {
        double translationError = robotPose.getTranslation().getDistance(tag.scoringPose.getTranslation());
        double rotationError = Math.abs(
                robotPose.getRotation().minus(tag.scoringPose.getRotation()).getDegrees());
        return translationError < driveAlignTolerance.get() && rotationError < scoreRotationToleranceDeg.get();
    }

    public static Command alignToScorePose(Drivetrain drivetrain) {
        // Deferred so the tag is picked once when the button is pressed, instead of every loop
        // (re-picking mid-drive made the target jump between tags while driving around the station).
        return Commands.defer(
                () -> {
                    RobotState robotState = RobotState.getInstance();
                    ScoringTagLocation tag = getClosestScoringTag(robotState.getEstimatedPose());
                    if (tag == null) {
                        DriverStation.reportWarning("AutoAlign: no scoring tags available", false);
                        return Commands.none();
                    }
                    Logger.recordOutput("AutoAlign/SelectedTagID", tag.tagID);
                    Logger.recordOutput("AutoAlign/ScoringPose", tag.scoringPose);

                    Debouncer atGoalDebounce = new Debouncer(0.1, Debouncer.DebounceType.kRising);

                    return drivetrain.driveToPoseCommand(
                            () -> {
                                Pose2d alignPose = robotState.getPoseWhileAligning(tag);
                                Pose2d target = getAlignDriveTarget(alignPose, tag);
                                Logger.recordOutput("AutoAlign/visionEstimatePose", alignPose);
                                Logger.recordOutput("AutoAlign/DriveTarget", target);
                                return target;
                            },
                            // Feedback must use the same pose the target was computed from,
                            // otherwise the single-tag correction never actually moves the robot.
                            () -> robotState.getPoseWhileAligning(tag),
                            // Only finish at the real scoring pose, not at an avoidance waypoint.
                            () -> atGoalDebounce.calculate(atScoringPose(robotState.getPoseWhileAligning(tag), tag)));
                },
                Set.of(drivetrain));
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
