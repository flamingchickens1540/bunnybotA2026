package org.team1540.robot.subsystems.Intake;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

/** CAN ID, roller voltages, current limits, and motor settings for the intake. */
public final class IntakeConstants {
    /** CAN ID of the intake TalonFX. */
    public static final int motorID = 7;
    /** Motor rotations per roller rotation. Not used yet. */
    public static final double gearRatio = 2;

    // Upright cone is the normal case. A tipped cone uses the opposite roller direction for everything,
    // so the tipped voltages are the upright ones negated.
    /** Volts to pull in an upright cone. */
    public static final double intakeVolts = 6;
    /** Volts to push out an upright cone. */
    public static final double outtakeVolts = -6;
    /** Small voltage that keeps an upright cone from slipping out. */
    public static final double holdVolts = 1;

    /** Volts to pull in a tipped cone. */
    public static final double tippedIntakeVolts = -intakeVolts;
    /** Volts to push out a tipped cone. */
    public static final double tippedOuttakeVolts = -outtakeVolts;
    /** Small voltage that keeps a tipped cone from slipping out. */
    public static final double tippedHoldVolts = -holdVolts;

    /** Supply current limit, in amps. */
    public static final double intakeSupplyLimitAmps = 40;
    /** Whether the supply current limit is applied. */
    public static final boolean supplyCurrentLimitEnabled = true;

    /** Stator current limit, in amps. Caps squeeze on a held cone. */
    public static final double intakeStatorLimit = 30;
    /** Whether the stator current limit is applied. */
    public static final boolean statorCurrentLimitEnabled = true;

    /** Motor direction that makes positive voltage pull a cone in. */
    public static final InvertedValue intakeInverted = InvertedValue.CounterClockwise_Positive;
    /** What the rollers do with no output. */
    public static final NeutralModeValue intakeNeutralMode = NeutralModeValue.Coast;
}
