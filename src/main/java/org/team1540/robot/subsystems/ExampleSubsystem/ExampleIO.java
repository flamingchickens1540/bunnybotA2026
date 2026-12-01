package org.team1540.robot.subsystems.ExampleSubsystem;

import org.littletonrobotics.junction.AutoLog;

public interface ExampleIO {
    @AutoLog
    class ExampleInputs{
        public boolean exampleMotorConnected = true;
        public double exampleMotorStatorCurrentAmps = 0.0;
        public double exampleMotorSupplyCurrentAmps = 0.0;
        public double exampleMotorTempCelsius = 0.0;
    }
    default void updateInputs(ExampleInputs inputs) {}
    default void setExampleMotorVoltage(double voltage) {}


//wrist may need to change angle and turn weird once elevator goes higher and higher
}
