package org.team1540.robot.controls;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class DriverControls {

    public final GenericHID hid;

    public final Trigger zeroDriveOrientation;

    public final Trigger intakeTipped;
    public final Trigger intake;

    public final Trigger drop;
    public final Trigger dropInverse;

    public final Trigger outtakeTipped;
    public final Trigger outtake;

    public final Trigger zeroAll;

    public final Trigger stowNormal;
    public final Trigger stowInverse;

    public CommandXboxController controller;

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
