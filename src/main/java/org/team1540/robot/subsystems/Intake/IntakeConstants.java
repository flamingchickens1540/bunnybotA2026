package org.team1540.robot.subsystems.Intake;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

public final class IntakeConstants {
    public static final int motorID = 7;
    public static final double gearRatio = 2;

    // Upright cone is the normal case. A tipped cone uses the opposite roller direction for everything,
    // so the tipped voltages are the upright ones negated.
    public static final double intakeVolts = 6;
    public static final double outtakeVolts = -6;
    public static final double holdVolts = 1;

    public static final double tippedIntakeVolts = -intakeVolts;
    public static final double tippedOuttakeVolts = -outtakeVolts;
    public static final double tippedHoldVolts = -holdVolts;

    public static final double intakeSupplyLimitAmps = 40;
    public static final boolean supplyCurrentLimitEnabled = true;

    public static final double intakeStatorLimit = 30;
    public static final boolean statorCurrentLimitEnabled = true;

    public static final InvertedValue intakeInverted = InvertedValue.CounterClockwise_Positive;
    public static final NeutralModeValue intakeNeutralMode = NeutralModeValue.Coast;
}
