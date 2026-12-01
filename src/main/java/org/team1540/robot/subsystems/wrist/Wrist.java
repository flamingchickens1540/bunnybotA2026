package org.team1540.robot.subsystems.wrist;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Alert;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.team1540.robot.subsystems.wrist.WristIO.WristInputs;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.AutoLog;
import org.team1540.robot.Constants;
import org.team1540.robot.util.LoggedTunableNumber;

public class Wrist extends SubsystemBase {

    private final WristIO io;
    //passed and initiated in constructor

    //build for auto logger i think
    WristInputsAutoLogged inputs = new WristInputsAutoLogged(); 
    //expand, what inputs do you need?

    

    //pid or maybe trapezoidal profile motion profile?? apparently better for hardwear and very effective for end effectors?
    //angles and pivots and setpoints
    //wrist may need to change angle and turn weird once elevator goes higher and higher



    //constructor
    public Wrist(WristIO io) {
        this.io = io;
        //what else?
    }

    /**
     * Example command factory method.
     *
     * @return a command
     */
    public Command exampleMethodCommand() {
        // Inline construction of command goes here.
        // Subsystem::RunOnce implicitly requires `this` subsystem.
        return runOnce(
                () ->
                     io.setVoltage(12)//set to full forwards
                ).andThen(Commands.waitSeconds(2))
                .andThen(
                        ()-> io.setVoltage(-12)//set to full backwards
                        )
                .andThen(Commands.waitSeconds(2))
                .andThen(
                        ()-> io.setVoltage(-12)//set to full still
                );
    }
    
    
    /**
     * An example method querying a boolean state of the subsystem (for example, a digital sensor).
     *
     * @return value of some boolean subsystem state, such as a digital sensor.
     */
    public boolean exampleCondition()
    {
        // Query some boolean state, such as a digital sensor.
        return false;
    }
    
    
    @Override
    public void periodic()
    {
        // This method will be called once per scheduler run
        io.updateInputs(inputs);
        Logger.processInputs("Wrist", inputs);
    }
    
    
    @Override
    public void simulationPeriodic()
    {
        // This method will be called once per scheduler run during simulation
    }


    
}
