package org.team1540.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import org.team1540.robot.FieldConstants;
import org.team1540.robot.subsystems.Drivetrain.Drivetrain;
import org.team1540.robot.util.LoggedTunableNumber;
import org.team1540.robot.util.RobotState;

import java.lang.reflect.Array;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.Set;

import static org.team1540.robot.commands.AutoAlignCommands.scoringTagLocations;

public class AutoScoreCommands {
    private static final LoggedTunableNumber prepareDistanceFromCone =
            new LoggedTunableNumber("AutoScore/prepareDistanceFromCone", 2.0);


    public static Command alignAndScore(Drivetrain drivetrain){
        return Commands.defer(
                ()->{
                    Pose2d robotPose = RobotState.getInstance().getEstimatedPose();
                    ArrayList<Pose2d> poses = new ArrayList<>();
                    for (int i = 1; i<= 8; i++) {
                        AutoAlignCommands.ScoringTagLocation tag = scoringTagLocations.get(i);
                        poses.add(tag.scoringPose);
                    }

                    Pose2d closestPose = robotPose.nearest(poses);


                    AutoAlignCommands.ScoringTagLocation closestTag =
                            scoringTagLocations.stream()
                                    .filter(tag -> tag.scoringPose.equals(closestPose))
                                    .findFirst()
                                    .orElseThrow();

                    return (AutoAlignCommands.alignToScorePose(closestTag,  drivetrain).score());
                },
                Set.of());

    }
}
