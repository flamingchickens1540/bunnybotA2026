package org.team1540.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.Set;
import org.team1540.robot.subsystems.Drivetrain.Drivetrain;
import org.team1540.robot.util.LoggedTunableNumber;

public class AutoScoreCommands {
    private static final LoggedTunableNumber prepareDistanceFromCone =
            new LoggedTunableNumber("AutoScore/prepareDistanceFromCone", 2.0);

    public static Command alignAndScore(Drivetrain drivetrain) {
        return Commands.defer(
                () -> {
                    return AutoAlignCommands.alignToScorePose(drivetrain).andThen(commandWristToScore());
                    //                    Pose2d robotPose = RobotState.getInstance().getEstimatedPose();
                    //
                    //                    if (scoringTagLocations.isEmpty()) {
                    //                        return Commands.none();
                    //                    }
                    //
                    //                    AutoAlignCommands.ScoringTagLocation closestTag = scoringTagLocations.stream()
                    //                            .min(Comparator.comparingDouble(
                    //                                    tag ->
                    // tag.scoringPose.getTranslation().getDistance(robotPose.getTranslation())))
                    //                            .orElseThrow();
                    //
                    //                    Logger.recordOutput("AutoScore/RobotPose", robotPose);
                    //                    Logger.recordOutput("AutoScore/ClosestPose", closestTag.scoringPose);
                    //                    Logger.recordOutput(
                    //                            "AutoScore/Distance",
                    //
                    // robotPose.getTranslation().getDistance(closestTag.scoringPose.getTranslation()));
                },
                Set.of(drivetrain));
    }

    public static Command alignAndIntake(Drivetrain drivetrain) {
        return Commands.defer(
                () -> {
                    return AutoAlignCommands.alignToPickupPose(drivetrain).andThen(commandWristToPickup());
                },
                Set.of(drivetrain));
    }

    public static Command commandWristToPickup() {
        return Commands.none();
    }

    public static Command commandWristToScore() {
        return Commands.none();
    }
}
