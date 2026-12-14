package org.team1540.robot.controls;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * Button map for the driver's Xbox controller. Each field is a {@link Trigger} that
 * {@link org.team1540.robot.RobotContainer} binds to a command.
 *
 * <ul>
 *   <li>Start: reset field-relative forward to where the robot is facing
 *   <li>Back: zero the arm, wrist, and elevator against their hard stops
 *   <li>Left trigger / right trigger: intake / outtake a tipped cone
 *   <li>Left bumper / right bumper: intake / outtake an upright cone
 *   <li>D-pad up / down: drop position, normal / inverted
 *   <li>D-pad left: stow
 *   <li>D-pad right: stow inverted (not bound yet)
 * </ul>
 */
public class DriverControls {

    /** Raw HID, for rumble and direct axis reads. */
    public final GenericHID hid;

    /** Start: reset field-relative forward to where the robot is facing. */
    public final Trigger zeroDriveOrientation;

    /** Left trigger: go to the tipped-cone intake preset and run the intake. */
    public final Trigger intakeTipped;
    /** Left bumper: go to the upright-cone intake preset and run the intake. */
    public final Trigger intake;

    /** D-pad up: go to the normal drop preset. */
    public final Trigger drop;
    /** D-pad down: go to the inverted (wrist flipped) drop preset. */
    public final Trigger dropInverse;

    /** Right trigger: push out a tipped cone while held. */
    public final Trigger outtakeTipped;
    /** Right bumper: push out an upright cone while held. */
    public final Trigger outtake;

    /** Back: zero the arm, wrist, and elevator against their hard stops. */
    public final Trigger zeroAll;

    /** D-pad left: go to the stow preset. */
    public final Trigger stowNormal;
    /** D-pad right: inverted stow. Not bound to a command yet. */
    public final Trigger stowInverse;

    /** The underlying command controller. */
    public CommandXboxController controller;

    /** @param port Driver Station USB port the controller is plugged into */
    public DriverControls(int port) {
        controller = new CommandXboxController(port);
        hid = controller.getHID();

        zeroDriveOrientation = controller.start();
        zeroAll = controller.back();

        intakeTipped = controller.leftTrigger();
        outtakeTipped = controller.rightTrigger();

        intake = controller.leftBumper();
        outtake = controller.rightBumper();

        drop = controller.povUp();
        dropInverse = controller.povDown();

        stowNormal = controller.povLeft();
        stowInverse = controller.povRight();
    }
}
