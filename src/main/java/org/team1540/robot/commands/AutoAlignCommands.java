package org.team1540.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.FieldConstants;
import org.team1540.robot.subsystems.Drivetrain.Drivetrain;
import org.team1540.robot.subsystems.Drivetrain.DrivetrainConstants;
import org.team1540.robot.util.AllianceFlipUtil;
import org.team1540.robot.util.LoggedTunableNumber;
import org.team1540.robot.util.RobotState;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.Function;

import static org.team1540.robot.subsystems.Drivetrain.DrivetrainConstants.DRIVEBASE_RADIUS;


public class AutoAlignCommands {
    public static double APRILTAG_TO_CONE_CENTER_DISTANCE;

    public static ArrayList<ScoringTagLocation> scoringTagLocations = new ArrayList<>(List.of(
            new ScoringTagLocation(1),
            new ScoringTagLocation(2),
            new ScoringTagLocation(3),
            new ScoringTagLocation(4),
            new ScoringTagLocation(5),
            new ScoringTagLocation(6),
            new ScoringTagLocation(7),
            new ScoringTagLocation(8)
    ));


    public static class ScoringTagLocation {
        //distance from apriltag location of scoring pose
        private final double SCORING_OFFSET_VALUE = 0.5;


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
            //sets direction
            if (tagID == 1 || tagID == 2 || tagID == 8) {
                scoringOffset = new Transform2d(SCORING_OFFSET_VALUE, 0, Rotation2d.k180deg);
                side = "blue";
                isOnTagSide = (robotPose) -> robotPose.getX() > scoringPose.getX();
                coneCenter = tagPose3d.get().toPose2d().transformBy(new Transform2d(-1 * APRILTAG_TO_CONE_CENTER_DISTANCE, 0, Rotation2d.kZero));
            }
            if (tagID == 3) {
                scoringOffset = new Transform2d(0, -1 * SCORING_OFFSET_VALUE, Rotation2d.kCCW_90deg);
                side = "top";
                isOnTagSide = (robotPose) -> robotPose.getY() < scoringPose.getY();
                coneCenter = tagPose3d.get().toPose2d().transformBy(new Transform2d(0, APRILTAG_TO_CONE_CENTER_DISTANCE, Rotation2d.kZero));
            }
            if (tagID == 7) {
                scoringOffset = new Transform2d(0, SCORING_OFFSET_VALUE, Rotation2d.kCW_90deg);
                side = "bottom";
                isOnTagSide = (robotPose) -> robotPose.getY() > scoringPose.getY();
                coneCenter = tagPose3d.get().toPose2d().transformBy(new Transform2d(0, -1 * APRILTAG_TO_CONE_CENTER_DISTANCE, Rotation2d.kZero));
            }
            if (tagID == 4 || tagID == 5 || tagID == 6) {
                scoringOffset = new Transform2d(-1 * SCORING_OFFSET_VALUE, 0, Rotation2d.kZero);
                side = "red";
                isOnTagSide = (robotPose) -> robotPose.getX() < scoringPose.getX();
                coneCenter = tagPose3d.get().toPose2d().transformBy(new Transform2d(APRILTAG_TO_CONE_CENTER_DISTANCE, 0, Rotation2d.kZero));
            }

            if (tagPose3d.isEmpty()) {
                DriverStation.reportWarning("Scoring Tag " + tagID + " not found on AprilTag map", false);
            } else {
                scoringPose = tagPose3d.get().toPose2d();
                scoringPose.transformBy(scoringOffset);
            }
        }
    }

        private static final LoggedTunableNumber stationAvoidanceLookaheadDeg =
                new LoggedTunableNumber("AutoAlign/StationAvoidanceLookaheadDeg", 20);

        private boolean doesntHitStation(Pose2d robotPose, ScoringTagLocation tag) {
            double distanceToCone = robotPose.getTranslation().getDistance(tag.coneCenter.getTranslation()) - DRIVEBASE_RADIUS * Math.pow(2, 0.5);
            if (distanceToCone > APRILTAG_TO_CONE_CENTER_DISTANCE * Math.pow(2, 0.5) + 0.2) return true;
            return false;
        }

        private double distanceToStation(Pose2d robotPose, ScoringTagLocation tag) {
            return robotPose.getTranslation().getDistance(tag.coneCenter.getTranslation()) - DRIVEBASE_RADIUS * Math.pow(2, 0.5) - APRILTAG_TO_CONE_CENTER_DISTANCE * Math.pow(2, 0.5);
        }

        public static final LoggedTunableNumber targetAvoidanceRadiusMeters = new LoggedTunableNumber(
                "AutoAlign/targetAvoidanceRadiusMetrs", APRILTAG_TO_CONE_CENTER_DISTANCE * Math.pow(2, 1 / 2) + DRIVEBASE_RADIUS + 0.5);

        private static Pose2d getAlignDriveTarget(Pose2d robotPose, ScoringTagLocation tag) {
            double DESIRED_DISTANCE_FROM_CONE = 0.5;


            if (tag.isOnTagSide.apply(robotPose)) {
                Rotation2d angle = robotPose.getTranslation().minus(tag.coneCenter.getTranslation()).getAngle();
                Translation2d position = tag.coneCenter.transformBy(new Transform2d(angle.getCos() * DESIRED_DISTANCE_FROM_CONE, angle.getSin() * DESIRED_DISTANCE_FROM_CONE, Rotation2d.kZero)).getTranslation();
                return new Pose2d(position, angle);
            }

            if (robotPose.getTranslation().getDistance(tag.coneCenter.getTranslation()) > targetAvoidanceRadiusMeters.getAsDouble()){
                return new Pose2d(
                        tag.coneCenter
                                .transformBy(new Transform2d(targetAvoidanceRadiusMeters.get(), 0.0, Rotation2d.kZero))
                                .getTranslation()
                                .rotateAround(tag.coneCenter.getTranslation(), tag.coneCenter.relativeTo(robotPose).getRotation()),
                        robotPose.getRotation());
            }

            Rotation2d lookahead = new Rotation2d(Math.toDegrees(stationAvoidanceLookaheadDeg.getAsDouble()));

            Pose2d waypointCCW = new Pose2d( tag.coneCenter
                    .transformBy(new Transform2d(targetAvoidanceRadiusMeters.get(), 0.0, Rotation2d.kZero))
                    .getTranslation()
                    .rotateAround(tag.coneCenter.getTranslation(), lookahead),
                    robotPose.getRotation());

            Pose2d waypointCW = new Pose2d( tag.coneCenter
                    .transformBy(new Transform2d(targetAvoidanceRadiusMeters.get(), 0.0, Rotation2d.kZero))
                    .getTranslation()
                    .rotateAround(tag.coneCenter.getTranslation(), lookahead.unaryMinus()),
                    robotPose.getRotation());

            return tag.scoringPose.nearest(Set.of(waypointCW,waypointCCW));
        }
//
//    private static ArrayList<Pose2d> pickupPoses = new ArrayList<>();
//        private Pose2d topLeft = new Pose2d( );
//        private Pose2d bottomLeft = topLeft.transformBy(Units.inchesToMeters(96))
//
//        private static Pose2d getPickupDriveTarget(){
//            for (int i =0; )
//
//
//            if (AllianceFlipUtil)
//        }




        public static Command alignToScorePose(ScoringTagLocation tag, Drivetrain drivetrain) {
            return drivetrain.driveToPoseCommand(
                    () -> {
                        Pose2d poseEstimate = RobotState.getInstance().getPoseWhileAligning(tag);
                        Pose2d target = getAlignDriveTarget(poseEstimate, tag);
                        Logger.recordOutput("AutoAlign/DriveTarget", target);
                        return target;
                    }, () -> RobotState.getInstance().getEstimatedPose()
            );
        }

        public static Command alignToPickupPose(Drivetrain drivetrain){
            return drivetrain.driveToPoseCommand(
                    ()-> {
                        Pose2d target = RobotState.getInstance().getEstimatedPose().nearest(pickupPoses);
                        Logger.recordOutput("AutoAlign/DriveTarget", target);
                        return target;
                    },()-> RobotState.getInstance().getEstimatedPose();
            );
        }
    }
