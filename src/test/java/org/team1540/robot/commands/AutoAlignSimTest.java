package org.team1540.robot.commands;

import static org.junit.jupiter.api.Assertions.*;
import static org.team1540.robot.subsystems.Drivetrain.DrivetrainConstants.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.team1540.robot.FieldConstants;
import org.team1540.robot.util.swerve.AutoAlignController;

/**
 * Drives a simple simulated robot with the real auto-align target logic and controller, from many start poses
 * around every scoring tag, and checks that it reaches the scoring pose without driving through the station.
 */
class AutoAlignSimTest {
    private static final double DT = 0.02;
    private static final double MAX_ACCEL_MPS2 = 4.0; // what the real swerve can do, above the profile's limit
    private static final double TIMEOUT_SECS = 10.0;

    // Station footprint (square around the cone) grown by the robot's half-width: the robot center must stay out.
    private static final double STATION_HALF_WIDTH = AutoAlignCommands.APRILTAG_TO_CONE_CENTER_DISTANCE;
    private static final double ROBOT_HALF_WIDTH = 0.30;

    @BeforeAll
    static void initHal() {
        assertTrue(HAL.initialize(500, 0));
    }

    private record Result(
            boolean finished, double time, double finalError, double finalHeadingErrDeg, boolean hitStation) {}

    private static AutoAlignController makeController() {
        // Same gains and limits as Drivetrain
        return new AutoAlignController(
                1.0,
                0.0,
                0.0,
                3.3,
                3.0,
                0.0,
                MAX_LINEAR_SPEED_MPS * 0.6,
                MAX_LINEAR_ACCEL_MPS * 0.4,
                MAX_ANGULAR_SPEED_RAD_PER_SEC * 0.5,
                MAX_ANGULAR_ACCEL_RAD_PER_SEC * 0.5);
    }

    private static boolean insideStation(Pose2d robot, AutoAlignCommands.ScoringTagLocation tag) {
        Translation2d inCone = robot.relativeTo(tag.coneCenter).getTranslation();
        double limit = STATION_HALF_WIDTH + ROBOT_HALF_WIDTH;
        return Math.abs(inCone.getX()) < limit && Math.abs(inCone.getY()) < limit;
    }

    private static Result run(Pose2d start, AutoAlignCommands.ScoringTagLocation tag) {
        AutoAlignController controller = makeController();
        Pose2d[] pose = {start};
        ChassisSpeeds fieldVelocity = new ChassisSpeeds();
        controller.setGoal(() -> AutoAlignCommands.getAlignDriveTarget(pose[0], tag));
        int stepsAtGoal = 0; // the command debounces 0.1 s; WPILib's Debouncer reads the real clock, so count steps
        boolean hitStation = false;

        for (double t = 0; t < TIMEOUT_SECS; t += DT) {
            ChassisSpeeds robotVelocity = ChassisSpeeds.fromFieldRelativeSpeeds(fieldVelocity, pose[0].getRotation());
            ChassisSpeeds command = controller.calculate(pose[0], robotVelocity);
            ChassisSpeeds commandField = ChassisSpeeds.fromRobotRelativeSpeeds(command, pose[0].getRotation());

            // Acceleration-limited velocity tracking
            double dvx = commandField.vxMetersPerSecond - fieldVelocity.vxMetersPerSecond;
            double dvy = commandField.vyMetersPerSecond - fieldVelocity.vyMetersPerSecond;
            double dv = Math.hypot(dvx, dvy);
            double scale = dv > MAX_ACCEL_MPS2 * DT ? MAX_ACCEL_MPS2 * DT / dv : 1.0;
            fieldVelocity = new ChassisSpeeds(
                    fieldVelocity.vxMetersPerSecond + dvx * scale,
                    fieldVelocity.vyMetersPerSecond + dvy * scale,
                    commandField.omegaRadiansPerSecond);

            pose[0] = new Pose2d(
                    pose[0].getX() + fieldVelocity.vxMetersPerSecond * DT,
                    pose[0].getY() + fieldVelocity.vyMetersPerSecond * DT,
                    pose[0].getRotation().plus(Rotation2d.fromRadians(fieldVelocity.omegaRadiansPerSecond * DT)));
            hitStation |= insideStation(pose[0], tag);

            double err = pose[0].getTranslation().getDistance(tag.scoringPose.getTranslation());
            double headingErr = Math.abs(
                    pose[0].getRotation().minus(tag.scoringPose.getRotation()).getDegrees());
            stepsAtGoal = err < AutoAlignCommands.driveAlignTolerance.get() && headingErr < 1.0 ? stepsAtGoal + 1 : 0;
            if (stepsAtGoal * DT > 0.1) {
                return new Result(true, t, err, headingErr, hitStation);
            }
        }
        double err = pose[0].getTranslation().getDistance(tag.scoringPose.getTranslation());
        double headingErr = Math.abs(
                pose[0].getRotation().minus(tag.scoringPose.getRotation()).getDegrees());
        return new Result(false, TIMEOUT_SECS, err, headingErr, hitStation);
    }

    private static boolean onField(Pose2d p) {
        double margin = 0.45; // robot can't be closer than this to a wall
        return p.getX() > FieldConstants.fieldMinX + margin
                && p.getX() < FieldConstants.fieldMaxX - margin
                && p.getY() > FieldConstants.fieldMinY + margin
                && p.getY() < FieldConstants.fieldMaxY - margin;
    }

    @Test
    void reachesScoringPoseFromEverywhere() {
        List<String> failures = new ArrayList<>();
        int runs = 0;
        double worstTime = 0;
        for (AutoAlignCommands.ScoringTagLocation tag : AutoAlignCommands.scoringTagLocations) {
            // Start poses on rings around the cone: every bearing, several distances and headings
            for (double distance : new double[] {0.9, 1.3, 2.0, 3.0}) {
                for (int bearingDeg = -180; bearingDeg < 180; bearingDeg += 15) {
                    for (int headingDeg : new int[] {0, 90, 180, 270}) {
                        Translation2d offset = new Translation2d(distance, Rotation2d.fromDegrees(bearingDeg));
                        Pose2d start = new Pose2d(
                                tag.coneCenter
                                        .transformBy(new Transform2d(offset, Rotation2d.kZero))
                                        .getTranslation(),
                                Rotation2d.fromDegrees(headingDeg));
                        if (!onField(start) || insideStation(start, tag)) continue;

                        Result r = run(start, tag);
                        runs++;
                        worstTime = Math.max(worstTime, r.time());
                        if (!r.finished() || r.hitStation()) {
                            failures.add(String.format(
                                    "tag %d from bearing %d deg, %.1f m, heading %d: finished=%s time=%.2f err=%.3f m"
                                            + " headingErr=%.1f deg hitStation=%s",
                                    tag.tagID,
                                    bearingDeg,
                                    distance,
                                    headingDeg,
                                    r.finished(),
                                    r.time(),
                                    r.finalError(),
                                    r.finalHeadingErrDeg(),
                                    r.hitStation()));
                        }
                    }
                }
            }
        }
        System.out.printf("auto-align sim: %d runs, %d failures, slowest %.2f s%n", runs, failures.size(), worstTime);
        failures.stream().limit(40).forEach(System.out::println);
        assertTrue(runs > 500);
        assertTrue(failures.isEmpty(), failures.size() + " failures");
    }
}
