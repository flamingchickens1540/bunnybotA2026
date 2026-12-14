// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.team1540.robot.subsystems.ExampleSubsystem;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * Template to copy when adding a subsystem. Not used by the robot. A real subsystem should follow
 * the same pattern as {@link org.team1540.robot.subsystems.Arm.Arm}: an IO interface, a TalonFX
 * implementation, a constants class, and static createReal/createDummy factories.
 */
public class ExampleSubsystem extends SubsystemBase {
    ExampleIOTalonFX io = new ExampleIOTalonFX();

    public ExampleSubsystem() {}

    public Command exampleMethodCommand() {
        return runOnce(() -> io.setExampleMotorVoltage(12))
                .andThen(Commands.waitSeconds(2))
                .andThen(() -> io.setExampleMotorVoltage(-12))
                .andThen(Commands.waitSeconds(2))
                .andThen(() -> io.setExampleMotorVoltage(-12));
    }

    public boolean exampleCondition() {
        return false;
    }

    @Override
    public void periodic() {}

    @Override
    public void simulationPeriodic() {}
}
