package org.team1540.robot.subsystems.Intake;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

public final class IntakeConstants {
    // need intake motor CAN ID, will be found later w Phoenix tuner
    public static final int motorID = -1;
    // from documentation
    public static final double gearRatio = 2;

    public static final double intakeVolts = 6;
    public static final double outtakeVolts = -6;

    public static final double intakeSupplyLimitAmps = 45;
    public static final boolean supplyCurrentLimitEnabled = true;

    // need to verify before deployment
    public static final InvertedValue intakeInverted = InvertedValue.Clockwise_Positive;
    public static final NeutralModeValue intakeNeutralMode = NeutralModeValue.Coast;

    // need to get stator current limit --- placeholder
    public static final double intakeStatorLimit = 0;
}
