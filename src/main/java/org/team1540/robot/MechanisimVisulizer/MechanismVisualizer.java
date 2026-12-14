package org.team1540.robot.MechanisimVisulizer;
// carriage goes first hits the top of the elevator and goes up
// carriage =1
// intake = 2
// elevator stage = 0

// 20 in to first stage of travel 0.508 meters
// 41 in total length of travel 1.0414
/**
 * This class is meant to simulate the robot in its most basic form.
 *
 * File Key:
 * model.glb -> drivetrain and static parts of the robot
 * model_0.glb -> the elevators stage
 * model_1.glb -> represents the main carriage
 * model_3.glb -> the part that rotates around the main carriage basically the part moved by the arm
 * model_2.glb -> the part that rotates around the arm the part moved by the wrist
 */
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.commands.AutoScoreCommands;
import org.team1540.robot.subsystems.Drivetrain.Drivetrain;
import org.team1540.robot.util.RobotState;

public class MechanismVisualizer {
    // 18lb total carriage
    // stage is 3 lb

    // 47.75/2mm

    private final Joystick copilot = new Joystick(1);
    private final CommandJoystick commandCopilot = new CommandJoystick(1);

    private final Joystick envision = new Joystick(2);
    private final CommandJoystick commandEnvision = new CommandJoystick(2);

    Pose3d robotPos = new Pose3d();
    double elevatorGearing = 1;
    ElevatorSim elevatorSim = new ElevatorSim(
            DCMotor.getFalcon500(2),
            MechanismVisualizerConstants.elevatorGearRatio,
            12.92738, // carriage mass (kg) 18 lb
            MechanismVisualizerConstants.drumRadiusMeters, // drum radius (m) 47.75/2mm
            0.0, // min height (m)
            1.0414, // max height (m)
            true, // simulate gravity
            0.0, // starting height (m)
            MechanismVisualizerConstants.elevatorPositionStandardDeviation, // position measurement std dev (m)
            MechanismVisualizerConstants.elevatorVelocityStandardDeviation // velocity measurement std dev (m/s)
            );
    ProfiledPIDController elevatorPIDController =
            new ProfiledPIDController(120, 0, 0, new TrapezoidProfile.Constraints(5, 5000));

    SingleJointedArmSim armSim = new SingleJointedArmSim(
            DCMotor.getKrakenX60(1),
            1 / MechanismVisualizerConstants.armGearRatio,
            MechanismVisualizerConstants.armMOIWorstMetersKG,
            MechanismVisualizerConstants.armRadiusMeters,
            Math.PI / 2,
            3 * Math.PI / 2,
            true,
            Math.PI,
            MechanismVisualizerConstants.armPositionStandardDeviation,
            MechanismVisualizerConstants.armVelocityStandardDeviation);
    ProfiledPIDController armPIDController =
            new ProfiledPIDController(10, 0, 0, new TrapezoidProfile.Constraints(5, 5000));
    SingleJointedArmSim wristSim = new SingleJointedArmSim(
            DCMotor.getKrakenX60(1),
            MechanismVisualizerConstants.wristGearRatio,
            MechanismVisualizerConstants.wristMOIWithoutCone,
            MechanismVisualizerConstants.wristRadiusMeters,
            Math.PI / 2,
            3 * Math.PI / 2,
            false,
            0,
            MechanismVisualizerConstants.wristPositionStandardDeviation,
            MechanismVisualizerConstants.wristVelocityStandardDeviation);
    ProfiledPIDController wristPIDController =
            new ProfiledPIDController(1, 0, 0, new TrapezoidProfile.Constraints(5, 5000));

    private final Drivetrain drivetrain;

    public MechanismVisualizer(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
        configureBindings();
        armPIDController.setGoal(Math.PI);
    }

    private final SwerveRequest.FieldCentric simDrive = new SwerveRequest.FieldCentric();

    public void configureBindings() {
        // this part of the code configures the bindings for moving around with wasd
        //
        //        MechanismVisualizerZero.forward.whileTrue(Commands.run(() -> {
        //            robotPos = new Pose3d(
        //                    robotPos.getX() + MechanismVisualizerConstants.drivetrainspeedMPT,
        //                    robotPos.getY(),
        //                    robotPos.getZ(),
        //                    robotPos.getRotation());
        //        }));
        //        MechanismVisualizerZero.backward.whileTrue(Commands.run(() -> {
        //            robotPos = new Pose3d(
        //                    robotPos.getX() - MechanismVisualizerConstants.drivetrainspeedMPT,
        //                    robotPos.getY(),
        //                    robotPos.getZ(),
        //                    robotPos.getRotation());
        //        }));
        //        MechanismVisualizerZero.left.whileTrue(Commands.run(() -> {
        //            robotPos = new Pose3d(
        //                    robotPos.getX(),
        //                    robotPos.getY() + MechanismVisualizerConstants.drivetrainspeedMPT,
        //                    robotPos.getZ(),
        //                    robotPos.getRotation());
        //        }));
        //        MechanismVisualizerZero.right.whileTrue(Commands.run(() -> {
        //            robotPos = new Pose3d(
        //                    robotPos.getX(),
        //                    robotPos.getY() - MechanismVisualizerConstants.drivetrainspeedMPT,
        //                    robotPos.getZ(),
        //                    robotPos.getRotation());
        //        }));

        drivetrain.setDefaultCommand(drivetrain.percentDriveCommand(
                () -> new Translation2d(
                        (MechanismVisualizerZero.forward.getAsBoolean() ? 0.9 : 0)
                                - (MechanismVisualizerZero.backward.getAsBoolean() ? 0.9 : 0),
                        (MechanismVisualizerZero.left.getAsBoolean() ? 0.9 : 0)
                                - (MechanismVisualizerZero.right.getAsBoolean() ? 0.9 : 0)),
                () -> 0.0));
        // binds stuff to the elevator pid
        MechanismVisualizerOne.elevatorUp.whileTrue(Commands.runOnce(() -> {
            elevatorPIDController.reset(elevatorSim.getPositionMeters());
            elevatorPIDController.setGoal(1.014);
        })); // todo: bind to envision as well
        MechanismVisualizerOne.elevatorDown.whileTrue(Commands.runOnce(() -> {
            elevatorPIDController.reset(elevatorSim.getPositionMeters());
            elevatorPIDController.setGoal(0);
        })); // todo: bind to envision as well

        // bind stuff to the arm pid
        MechanismVisualizerOne.armRotate.whileTrue(Commands.runOnce(() -> {
            wristPIDToSetpoint(Math.PI);
        }));
        MechanismVisualizerOne.armRotateBack.whileTrue(Commands.runOnce(() -> {
            wristPIDToSetpoint(3 * Math.PI / 2);
        }));

        MechanismVisualizerOne.autoAlignScore.whileTrue(AutoScoreCommands.alignAndScore(drivetrain));

        MechanismVisualizerOne.autoAlignIntake.whileTrue(AutoScoreCommands.alignAndIntake(drivetrain));
    }

    public void armPIDToSetpoint(double radiens) {
        armPIDController.reset(armSim.getAngleRads());
        armPIDController.setGoal(radiens); // good pi/2 is max
    }

    public void wristPIDToSetpoint(double radiens) {
        wristPIDController.reset(wristSim.getAngleRads());
        wristPIDController.setGoal(radiens); // good pi/2 is max
    }

    public void update() {
        // tuning
        // elevator pid logic
        Logger.recordOutput("zeroFinalComponentPoses", new Pose3d(), new Pose3d(), new Pose3d(), new Pose3d());
        elevatorSim.setInputVoltage(elevatorPIDController.calculate(elevatorSim.getPositionMeters()));
        elevatorSim.update(0.02);

        armSim.setInputVoltage(armPIDController.calculate(armSim.getAngleRads()));
        armSim.update(0.02);

        Pose3d elevatorPose = new Pose3d(0, 0, elevatorSim.getPositionMeters(), new Rotation3d());
        Pose3d armPose =
                elevatorPose.plus(new Transform3d(0.24, 0, 0.224, new Rotation3d(0, armSim.getAngleRads(), 0)));
        Pose3d wristPose = armPose.plus(new Transform3d(
                new Translation3d(-MechanismVisualizerConstants.armRadiusMeters, 0.0, 0.0),
                new Rotation3d(0.0, wristSim.getAngleRads(), 0)));

        wristSim.setInputVoltage(wristPIDController.calculate(wristSim.getAngleRads()));
        wristSim.update(0.02);
        Logger.recordOutput(
                "FinalComponentPoses",
                // elevator
                new Pose3d(
                        0,
                        0,
                        (elevatorSim.getPositionMeters() > 0.508) ? elevatorSim.getPositionMeters() - 0.508 : 0,
                        new Rotation3d()),
                // carriage
                elevatorPose,
                // end-effector
                wristPose,
                // Arm
                armPose);
        Logger.recordOutput("FinalMain", new Pose3d(RobotState.getInstance().getEstimatedPose()));
    }
}
