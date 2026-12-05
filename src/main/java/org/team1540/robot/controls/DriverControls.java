package org.team1540.robot.controls;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.DoubleSupplier;

public class DriverControls {
    public static final DriverControls EnvisionController = new DriverControls(0);

    public final GenericHID hid;

    public final DoubleSupplier driveX; // Drive forward/back
    public final DoubleSupplier driveY; // Drive left/right
    public final DoubleSupplier driveRotation; // Drive rotation

    public final Trigger zeroDriveOrientation; // Zero field orientation controls

    public final Trigger zeroArm;

    public final Trigger intakeTipped;
    public final Trigger intakeInverse;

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

        zeroArm = controller.a();

        intakeTipped = controller.povLeft();
        intakeInverse = controller.povRight();
    }
}
