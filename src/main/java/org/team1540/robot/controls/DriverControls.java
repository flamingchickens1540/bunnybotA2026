package org.team1540.robot.controls;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.DoubleSupplier;

public class DriverControls {

    public final GenericHID hid;

    public final DoubleSupplier driveX;
    public final DoubleSupplier driveY;
    public final DoubleSupplier driveRotation;

    public final Trigger zeroDriveOrientation;

    public final Trigger intakeTipped;
    public final Trigger intakeUp;
    public final Trigger drop;

    public final Trigger zeroAll;
    public final Trigger zeroElevator;
    public final Trigger zeroArm;
    public final Trigger zeroWrist;

    public final Trigger moveElevUp;
    public final Trigger moveElevDown;

    public CommandXboxController controller;

    public DriverControls(int port) {
        controller = new CommandXboxController(port);
        hid = controller.getHID();

        driveX = () -> -controller.getLeftY();
        driveY = () -> -controller.getLeftX();
        driveRotation = () -> -controller.getRightX();

        zeroDriveOrientation = controller.povLeft();

        intakeTipped = controller.leftTrigger();
        intakeUp = controller.leftBumper();

        drop = controller.rightTrigger();

        zeroElevator = controller.x();
        zeroArm = controller.a();
        zeroWrist = controller.b();
        zeroAll = controller.y();

        moveElevUp = controller.povUp();
        moveElevDown = controller.povDown();
    }
}
