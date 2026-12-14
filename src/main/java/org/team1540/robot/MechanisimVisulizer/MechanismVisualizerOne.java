package org.team1540.robot.MechanisimVisulizer;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class MechanismVisualizerOne {
    private static final Joystick controller = new Joystick(1);

    public static Trigger elevatorUp = new Trigger(() -> controller.getRawButton(1));
    public static Trigger elevatorDown = new Trigger(() -> controller.getRawButton(2));

    public static Trigger armRotate = new Trigger(() -> controller.getRawButton(3));
    public static Trigger armRotateBack = new Trigger(() -> controller.getRawButton(4));

    public static Trigger autoAlignScore = new Trigger(() -> controller.getRawButton(5));
    public static Trigger autoAlignIntake = new Trigger(() -> controller.getRawButton(6));
}
