package org.team1540.robot.commands;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.FieldConstants;
import org.team1540.robot.subsystems.Drivetrain.Drivetrain;
import org.team1540.robot.util.RobotState;

import java.util.Optional;
import java.util.function.Supplier;


public class AutoAlignCommands {
    public enum ScoringTagLocation {
        TAG_1(1),
        TAG_2(2),
        TAG_3(3),
        TAG_4(4),
        TAG_5(5),
        TAG_6(6),
        TAG_7(7),
        TAG_8(8);
        //distance from apriltag location of scoring pose
       private static final double SCORING_OFFSET_VALUE = 0.5;
       public final int tagID;
       private final Optional<Pose3d> tagPose3d;
       public Pose2d scoringPose;
       Transform2d scoringOffset;

        ScoringTagLocation(int tagID){
           this.tagID = tagID;
           this.tagPose3d = FieldConstants.aprilTagLayout.getTagPose(tagID);
            //sets direction
           if (tagID == 1|| tagID == 2 ||tagID ==8) scoringOffset = new Transform2d(SCORING_OFFSET_VALUE,0, Rotation2d.k180deg);
           if (tagID == 3) scoringOffset = new Transform2d(0,-1* SCORING_OFFSET_VALUE, Rotation2d.kCCW_90deg);
           if (tagID == 7) scoringOffset = new Transform2d(0, SCORING_OFFSET_VALUE,Rotation2d.kCW_90deg);
           if (tagID == 4 || tagID == 5|| tagID ==6 ) scoringOffset = new Transform2d(-1*SCORING_OFFSET_VALUE, 0 ,Rotation2d.kZero);

           if (tagPose3d.isEmpty()){
               DriverStation.reportWarning("Scoring Tag "+ tagID +" not found on AprilTag map", false);
           }else{
              scoringPose = tagPose3d.get().toPose2d();
              scoringPose.transformBy(scoringOffset);
           }
       }
    }

    private static Pose2d getAlignDriveTarget(Pose2d robotPose, Pose2d goalPose){
        //TODO
        return new Pose2d(Translation2d.kZero,Rotation2d.kZero);
    }

    public static Command alignToScorePose(ScoringTagLocation tag, Drivetrain drivetrain) {
        return drivetrain.driveToPoseCommand(
                () ->{
                    Pose2d poseEstimate = RobotState.getInstance().getPoseWhileAligning(tag);
                    Pose2d target = getAlignDriveTarget(poseEstimate,tag.scoringPose);
                    Logger.recordOutput("AutoAlign/DriveTarget", target);
                    return target;
                }, ()-> RobotState.getInstance().getEstimatedPose()
        );
    }

}
