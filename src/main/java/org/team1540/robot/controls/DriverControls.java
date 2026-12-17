package org.team1540.robot.controls;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class DriverControls {

    public final GenericHID hid;

    public final Trigger zeroDriveOrientation;

    public final Trigger intakeTipped;
    public final Trigger intake;

    public final Trigger dropTipped;
    public final Trigger drop;

    public final Trigger zeroAll;

    public final Trigger stow;
    public final Trigger stowConeNormal;
    public final Trigger stowConeTipped;
    public final Trigger driveToAprilTag;

    public CommandXboxController controller;

    public DriverControls(int port) {

        controller = new CommandXboxController(port);
        hid = controller.getHID();

        zeroDriveOrientation = controller.start();
        zeroAll = controller.back();

        driveToAprilTag = controller.x();

        intakeTipped = controller.leftTrigger();
        dropTipped = controller.rightTrigger();

        intake = controller.leftBumper();
        drop = controller.rightBumper();

        stow = controller.a();
        stowConeNormal = controller.povLeft();
        stowConeTipped = controller.povRight();
    }
}
