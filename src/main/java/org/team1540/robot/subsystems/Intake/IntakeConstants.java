package org.team1540.robot.subsystems.Intake;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

/** Hardware ID, voltages, and current limits for the intake. */
public final class IntakeConstants {
    public static final int motorID = 7;
    public static final double gearRatio = 2;

    public static final double intakeVolts = -6;
    public static final double outtakeVolts = 6;

    public static final double intakeSupplyLimitAmps = 40;
    public static final boolean supplyCurrentLimitEnabled = true;

    public static final double intakeStatorLimit = 40;
    public static final boolean statorCurrentLimitEnabled = true;

    public static final InvertedValue intakeInverted = InvertedValue.CounterClockwise_Positive;
    public static final NeutralModeValue intakeNeutralMode = NeutralModeValue.Coast;
}
