package org.team1540.robot.autos;

import org.team1540.robot.subsystems.arm.Arm;
import org.team1540.robot.subsystems.drivetrain.Drivetrain;
import org.team1540.robot.subsystems.elevator.Elevator;
import org.team1540.robot.subsystems.endEffector.EndEffector;
import org.team1540.robot.subsystems.wrist.Wrist;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Consumer;

import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import choreo.Choreo;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class AutoConfigurator {
    public enum StartingLocation{
        LEFT(false),
        CENTER(false),
        RIGHT(true);
        
        public final boolean mirrored;

        StartingLocation(boolean mirrored){
            this.mirrored = mirrored;
        }
    }

    public enum AutoAction{
        INTAKECLOSE("IntakeClose"),
        INTAKESPECIFIC("IntakeSpecific"),
        SCORE_AGGRESSIVE("ScoreAggressive"),
        SCORE_SAFE("ScoreSafe"),
        SCORE_BACK("ScoreBack"),
        BLOCK("Block"),
        MOBILITY("Mobility"),
        NONE("");

        public final String trajectoryName;

        AutoAction(String trajectoryName) {
            this.trajectoryName = trajectoryName;
        }
    }

    private final AutoFactory autoFactory;
    
    private final Drivetrain driveTrain;
    private final Arm arm;
    private final Elevator elevator;
    private final Wrist wrist;
    private final EndEffector endEffector;
    
    private static final int MAX_ACTIONS = 3;
    private final List<LoggedDashboardChooser<AutoAction>> actionChoosers = new ArrayList<>();
    private final LoggedDashboardChooser<StartingLocation> startingLocationChooser = new LoggedDashboardChooser<>("Auto/Configurator/Starting Location");
    private final LoggedNetworkNumber blockTime = new LoggedNetworkNumber("Auto/Configurator/Block Time", 3);

    private AutoRoutineData selectedAuto;
    private final ArrayList<Consumer<AutoRoutineData>> changeListeners = new ArrayList<>();

    public AutoConfigurator(AutoFactory autoFactory, Drivetrain driveTrain, Arm arm, Elevator elevator, Wrist wrist, EndEffector endEffector){
        this.autoFactory = autoFactory;
        
        this.driveTrain = driveTrain;
        this.arm = arm;
        this.elevator = elevator;
        this.wrist = wrist;
        this.endEffector = endEffector;
        

        startingLocationChooser.addDefaultOption("Left", StartingLocation.LEFT);
        startingLocationChooser.addOption("Right", StartingLocation.RIGHT);
        startingLocationChooser.addOption("Center", StartingLocation.CENTER);

        startingLocationChooser.onChange(side -> updateListeners());

        for (int i = 0; i < MAX_ACTIONS; i++) {
            LoggedDashboardChooser<AutoAction> autoActionChooser = new LoggedDashboardChooser<>("Auto/Configurator/Action " + (i + 1));
            
            autoActionChooser.addDefaultOption("None", AutoAction.NONE);
            autoActionChooser.addOption("Intake Close", AutoAction.INTAKECLOSE);
            autoActionChooser.addOption("Intake Specific", AutoAction.INTAKESPECIFIC);
            autoActionChooser.addOption("Score Aggressive", AutoAction.SCORE_AGGRESSIVE);
            autoActionChooser.addOption("Score Safe", AutoAction.SCORE_SAFE);
            autoActionChooser.addOption("Score Back", AutoAction.SCORE_BACK);
            autoActionChooser.addOption("Block", AutoAction.BLOCK);
            autoActionChooser.addOption("Mobility", AutoAction.MOBILITY);

            autoActionChooser.onChange(val -> updateListeners());
            actionChoosers.add(autoActionChooser);
        }

        updateListeners();
    }

    public AutoRoutineData getSelectedAuto() {
        return selectedAuto;
    }

    private void updateSelectedAuto() {
        StartingLocation startingLocation = startingLocationChooser.get();

        if (startingLocation == null) {return;}
        
        String name = startingLocation.name();
        List<AutoTrajectory> trajectories = new ArrayList<>();
        AutoRoutine routine = autoFactory.newRoutine(name);

        routine.active().onTrue(arm.zeroCommand().withTimeout(1.0).withName("ZeroArmCommand"));
        routine.active().onTrue(elevator.zeroCommand().withTimeout(1.0).withName("ZeroElevatorCommand"));
        routine.active().onTrue(wrist.zeroCommand().withTimeout(1.0).withName("ZeroWristCommand"));
        routine.active().onTrue(endEffector.zeroCommand().withTimeout(1.0).withName("ZeroEndEffectorCommand"));

        Trigger nextTrigger = routine.active();

        for (int i = 0; i < actionChoosers.size(); i++) {
            AutoAction action = actionChoosers.get(i).get();
            if (action == null || action == AutoAction.NONE) continue;

            name += "_" + action.name();

            boolean isLastAction = actionChoosers.subList(i + 1, actionChoosers.size())
                .stream()
                .allMatch(c -> c.get() == null || c.get() == AutoAction.NONE);
            nextTrigger = addAction(routine, action, startingLocation, nextTrigger, trajectories, isLastAction);
        }

        List<Pose2d> trajectoryPoints = trajectories.stream()
                .collect(
                        ArrayList::new,
                        (list, traj) ->
                                list.addAll(List.of(traj.getRawTrajectory().getPoses())),
                        ArrayList::addAll);
        
        Optional<Pose2d> startingPose = trajectories.isEmpty()
            ? Optional.empty()
            : trajectories.get(0).getRawTrajectory().getInitialPose(false);

        selectedAuto = new AutoRoutineData(
            name,
            startingLocation,
            startingPose,
            trajectoryPoints,
            routine.cmd()
        );
    }

    private Trigger addAction(AutoRoutine routine, AutoAction action, StartingLocation startingLocation, Trigger previousTrigger, List<AutoTrajectory> trajectories, boolean isLastAction) {
        Trajectory<SwerveSample> rawTraj = Choreo.<SwerveSample>loadTrajectory(action.name()).orElseThrow();
        if (startingLocation.mirrored) {
            rawTraj = rawTraj.mirrorY();
        }
        AutoTrajectory traj = routine.trajectory(rawTraj);
        trajectories.add(traj);

        Trigger nextStepTrigger = traj.done();

        previousTrigger.onTrue(traj.cmd());

        switch (action) {
            case INTAKECLOSE, INTAKESPECIFIC ->{
                nextStepTrigger = traj.doneDelayed(0.25).or(routine.observe(endEffector::hasGamePiece));
                traj.atTime("Intake").onTrue(
                    endEffector.intakeCommand().until(nextStepTrigger).withName("AutoIntakeCommand"));
            }
            case SCORE_AGGRESSIVE, SCORE_SAFE, SCORE_BACK -> {
                nextStepTrigger = traj.doneDelayed(0.25).or(traj.done().and(routine.observe(() -> !endEffector.hasGamePiece())));
                
                traj.atTime("Prepare Score").onTrue(
                    Commands.none()); //TODO: Change this to the appropriate command for preparing all mechanisms for scoring
                
                traj.atTime("Score").onTrue(
                    endEffector.scoreCommand().until(nextStepTrigger).withName("AutoScoreCommand")
                );
            }
            case BLOCK -> {
                nextStepTrigger = isLastAction ? routine.observe(() -> false) : traj.doneDelayed(blockTime.get());
                traj.done().onTrue(
                    driveTrain.xLockCommand().until(nextStepTrigger).withName("AutoBlockCommand")
                );
            }
            case MOBILITY, NONE -> {}
        }
        
        return nextStepTrigger;
    }
    
    private void updateListeners() {
        updateSelectedAuto();
        changeListeners.forEach(action -> action.accept(selectedAuto));
    }

    public void addChangeListener(Consumer<AutoRoutineData> listener) {
        changeListeners.add(listener);
    }
}
