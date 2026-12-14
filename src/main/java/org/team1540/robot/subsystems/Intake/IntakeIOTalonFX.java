package org.team1540.robot.subsystems.Intake;

import static org.team1540.robot.subsystems.Intake.IntakeConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.*;

/** Intake IO for one TalonFX run open-loop, with supply and stator current limits. */
public class IntakeIOTalonFX implements IntakeIO {
    private static int getMotorID() {
        if (motorID < 0) throw new IllegalStateException("Confirm CAN ID of intake motor");
        else return motorID;
    }

    private final TalonFX motor = new TalonFX(getMotorID());

    private final StatusSignal<AngularVelocity> velocity = motor.getVelocity();
    private final StatusSignal<Voltage> appliedVoltage = motor.getMotorVoltage();
    private final StatusSignal<Current> supplyCurrent = motor.getSupplyCurrent();
    private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent();
    private final StatusSignal<Temperature> temperature = motor.getDeviceTemp();

    private final Debouncer motorConnectedDebounce = new Debouncer(0.5);

    public IntakeIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();

        config.CurrentLimits.SupplyCurrentLimitEnable = supplyCurrentLimitEnabled;
        config.CurrentLimits.SupplyCurrentLimit = intakeSupplyLimitAmps;

        config.CurrentLimits.StatorCurrentLimitEnable = statorCurrentLimitEnabled;
        config.CurrentLimits.StatorCurrentLimit = intakeStatorLimit;

        config.MotorOutput.Inverted = intakeInverted;

        config.MotorOutput.NeutralMode = intakeNeutralMode;

        BaseStatusSignal.setUpdateFrequencyForAll(
                50, velocity, appliedVoltage, supplyCurrent, statorCurrent, temperature);
        motor.getConfigurator().apply(config);
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        StatusCode status =
                BaseStatusSignal.refreshAll(velocity, appliedVoltage, supplyCurrent, statorCurrent, temperature);
        inputs.intakeConnected = motorConnectedDebounce.calculate(status.isOK());
        inputs.intakeMotorVelocityRPS = velocity.getValueAsDouble();
        inputs.intakeMotorAppliedVolts = appliedVoltage.getValueAsDouble();
        inputs.intakeMotorTempCelsius = temperature.getValueAsDouble();
        inputs.intakeStatorCurrentAmps = statorCurrent.getValueAsDouble();
        inputs.intakeSupplyCurrentAmps = supplyCurrent.getValueAsDouble();
    }

    @Override
    public void setIntakeVoltage(double newIntakeVoltage) {
        motor.setVoltage(newIntakeVoltage);
    }

    @Override
    public void setBrakeMode(boolean isBrakeMode) {
        if (isBrakeMode) motor.setNeutralMode(NeutralModeValue.Brake);
        else motor.setNeutralMode(NeutralModeValue.Coast);
    }
}
