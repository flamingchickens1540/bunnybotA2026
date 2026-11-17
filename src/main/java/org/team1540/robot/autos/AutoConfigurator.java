package org.team1540.robot.autos;

import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import choreo.auto.AutoFactory;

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

    public enum ScoreLocation{
        AGGRESSIVE,
        SAFE,
        BACK
    }

    public enum AutoAction{
        INTAKECLOSE,
        INTAKESPECIFIC,
        BLOCK,
        MOBILITY
    }

    private final AutoFactory autoFactory;
    /*
    private final Drivetrain driveTrain;
    private final Arm arm;
    private final Elevator elevator;
    private final Wrist wrist;
    private final EndEffector endEffector;
    */

    private final LoggedDashboardChooser<StartingLocation> startingLocationChooser = new LoggedDashboardChooser<>("Auto/Configurator/Starting Location");

    public AutoConfigurator(AutoFactory autoFactory/*, Drivetrain driveTrain, Arm arm, Elevator, Wrist wrist, EndEffector endEffector*/){
        this.autoFactory = autoFactory;
        /*
        this.driveTrain = driveTrain;
        this.arm = arm;
        this.elevator = elevator;
        this.wrist = wrist;
        this.endEffector = endEffector;
        */

        startingLocationChooser.addDefaultOption("Left", StartingLocation.LEFT);
        startingLocationChooser.addOption("Right", StartingLocation.RIGHT);
        startingLocationChooser.addOption("Center", StartingLocation.CENTER);
    }
}
