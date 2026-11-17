package org.team1540.robot.autos;

import static org.team1540.robot.autos.AutoConfigurator.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.List;
import java.util.Optional;

public record AutoRoutineData(String name, StartingLocation startingLocation, Optional<Pose2d> startingPose, List<Pose2d> trajectoryPoints, Command command) {}
