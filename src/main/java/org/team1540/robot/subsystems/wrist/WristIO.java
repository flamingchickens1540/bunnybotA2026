
package org.team1540.robot.subsystems.wrist;

import org.littletonrobotics.junction.AutoLog;
import edu.wpi.first.math.geometry.Rotation2d;

public interface WristIO {

    @AutoLog
    class WristInputs {
        public boolean wristMotorConnected = true;
        public Rotation2d wristPosition = new Rotation2d();
        public double wristVelocityRadPerSec = 0.0;
        public double wristAppliedVolts = 0.0;
        public double wristMotorStatorCurrentAmps = 0.0;
        public double wristMotorSupplyCurrentAmps = 0.0;
        public double wristMotorTempCelsius = 0.0;
    }

    default void updateInputs(WristInputs inputs) {}

    default void setVoltage(double voltage) {}
}
