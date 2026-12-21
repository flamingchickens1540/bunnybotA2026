package org.team1540.robot.controls;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class CopilotControls {

    public final CommandXboxController controller;

    public final Trigger zeroAll;
    public final Trigger zeroElevator;
    public final Trigger zeroArm;
    public final Trigger zeroWrist;

    public final Trigger runIntake;
    public final Trigger runOuttake;
    public final Trigger runIntakeTipped;
    public final Trigger runOuttakeTipped;

    public CopilotControls(int port) {
        controller = new CommandXboxController(port);

        zeroAll = controller.back();
        zeroElevator = controller.a();
        zeroArm = controller.b();
        zeroWrist = controller.x();

        // Rollers only, nothing else moves; run while held
        // Same layout as the driver: bumpers = upright, triggers = tipped
        runIntake = controller.leftBumper();
        runOuttake = controller.rightBumper();
        runIntakeTipped = controller.leftTrigger();
        runOuttakeTipped = controller.rightTrigger();
    }
}
