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

public class IntakeIOTalonFX implements IntakeIO {

    // reference to intake motor controller
    private final TalonFX motor;

    // declaring signal fields to read info from motor
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVoltage;
    private final StatusSignal<Current> supplyCurrent;
    private final StatusSignal<Current> statorCurrent;
    private final StatusSignal<Temperature> temperature;

    // requires 0.5 secs of successful communication b4 reporting motor to be connected
    private final Debouncer motorConnectedDebounce = new Debouncer(0.5);

    // no-arg constructor
    public IntakeIOTalonFX() {
        if (motorID < 0)
            throw new IllegalStateException(
                    "Confirm CAN ID of intake motor, as IDs cannot be negative." + "Verify with Phoenix tuner.");
        else motor = new TalonFX(motorID);

        // initializing signal fields
        velocity = motor.getVelocity();
        appliedVoltage = motor.getMotorVoltage();
        supplyCurrent = motor.getSupplyCurrent();
        statorCurrent = motor.getStatorCurrent();
        temperature = motor.getDeviceTemp();

        // create motor config
        TalonFXConfiguration config = new TalonFXConfiguration();

        config.CurrentLimits.SupplyCurrentLimitEnable = supplyCurrentLimitEnabled;
        config.CurrentLimits.SupplyCurrentLimit = intakeSupplyLimitAmps;

        config.CurrentLimits.StatorCurrentLimitEnable = statorCurrentLimitEnabled;
        config.CurrentLimits.StatorCurrentLimit = intakeStatorLimit;

        // need to confirm whether clockwise or counterclockwise direction of rotation is positive
        config.MotorOutput.Inverted = intakeInverted;

        // need to confirm whether initial neutral mode is brake or coast
        config.MotorOutput.NeutralMode = intakeNeutralMode;

        // 50 updates per second of status signals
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
        // if isBrakeMode is true, set intake motor to brake mode
        if (isBrakeMode) motor.setNeutralMode(NeutralModeValue.Brake);
        // otherwise, set intake motor to coast mode
        else motor.setNeutralMode(NeutralModeValue.Coast);
    }
}
