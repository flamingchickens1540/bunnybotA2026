package org.team1540.robot.MechanisimVisulizer;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class MechanismVisualizerZero {
    private static final Joystick controller = new Joystick(0);

    public static Trigger forward = new Trigger(() -> controller.getRawButton(1));
    public static Trigger backward = new Trigger(() -> controller.getRawButton(2));
    public static Trigger left = new Trigger(() -> controller.getRawButton(3));
    public static Trigger right = new Trigger(() -> controller.getRawButton(4));
}
