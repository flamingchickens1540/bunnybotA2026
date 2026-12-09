package org.team1540.robot.controls;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.DoubleSupplier;

public class DriverControls {
    public static final DriverControls EnvisionController = new DriverControls(0);

    public final GenericHID hid;

    public final DoubleSupplier driveX;
    public final DoubleSupplier driveY;
    public final DoubleSupplier driveRotation;

    public final Trigger zeroDriveOrientation;

    public final Trigger zeroArm;

    public final Trigger intakeTipped;
    public final Trigger zeroIntake;

    public final Trigger moveArmStraight;
    public final Trigger moveArmDown;

    public final Trigger moveArmUp;

    public DriverControls(int port) {
        CommandXboxController controller = new CommandXboxController(port);
        hid = controller.getHID();

        driveX = () -> -controller.getLeftY();
        driveY = () -> -controller.getLeftX();
        driveRotation = () -> -controller.getRightX();

        zeroDriveOrientation = controller.start();

        moveArmDown = controller.povDown();
        moveArmUp = controller.povUp();
        moveArmStraight = controller.povRight();

        zeroArm = controller.a();
        zeroIntake = controller.x();

        intakeTipped = controller.leftTrigger();
    }
}
