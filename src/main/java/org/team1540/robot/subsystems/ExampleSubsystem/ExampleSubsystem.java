// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.team1540.robot.subsystems.ExampleSubsystem;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * WPILib template subsystem kept as a reference for new subsystems. It is not used on the
 * robot.
 */
public class ExampleSubsystem extends SubsystemBase {
    ExampleIOTalonFX io = new ExampleIOTalonFX();
    //    ExampleInputsAutoLogged inputs = new ExampleInputsAutoLogged();
    /** Creates a new ExampleSubsystem. */
    public ExampleSubsystem() {}

    /**
     * Example command factory method.
     *
     * @return a command
     */
    public Command exampleMethodCommand() {
        // Inline construction of command goes here.
        // Subsystem::RunOnce implicitly requires `this` subsystem.
        return runOnce(
                        () -> io.setExampleMotorVoltage(12) // set to full forwards
                        )
                .andThen(Commands.waitSeconds(2))
                .andThen(
                        () -> io.setExampleMotorVoltage(-12) // set to full backwards
                        )
                .andThen(Commands.waitSeconds(2))
                .andThen(
                        () -> io.setExampleMotorVoltage(-12) // also full backwards; use 0 to stop
                        );
    }

    /**
     * An example method querying a boolean state of the subsystem (for example, a digital sensor).
     *
     * @return value of some boolean subsystem state, such as a digital sensor.
     */
    public boolean exampleCondition() {
        // Query some boolean state, such as a digital sensor.
        return false;
    }

    /** Runs once per scheduler loop. Does nothing yet. */
    @Override
    public void periodic() {
        // io.updateInputs(inputs);
    }

    /** Runs once per scheduler loop in simulation. Does nothing yet. */
    @Override
    public void simulationPeriodic() {
    }
}
