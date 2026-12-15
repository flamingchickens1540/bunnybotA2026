
package org.team1540.robot.subsystems.wrist;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

public class WristIOReal implements WristIO {

    private final TalonFX wristMotor =
            new TalonFX(WristConstants.WRIST_MOTOR_ID);

    private final StatusSignal<Angle> wristPosition =
            wristMotor.getPosition();

    private final StatusSignal<AngularVelocity> wristVelocity =
            wristMotor.getVelocity();

    private final StatusSignal<Voltage> wristAppliedVolts =
            wristMotor.getMotorVoltage();

    private final StatusSignal<Current> wristMotorStatorCurrent =
            wristMotor.getStatorCurrent();

    private final StatusSignal<Current> wristMotorSupplyCurrent =
            wristMotor.getSupplyCurrent();

    private final StatusSignal<Temperature> wristMotorTempCelsius =
            wristMotor.getDeviceTemp();

    private final Debouncer motorConnectedDebouncer =
            new Debouncer(0.5);

    public WristIOReal() {

        TalonFXConfiguration wristMotorConfiguration =
                new TalonFXConfiguration();

        wristMotorConfiguration.CurrentLimits.StatorCurrentLimitEnable = true;
        wristMotorConfiguration.CurrentLimits.StatorCurrentLimit =
                WristConstants.STATOR_CURRENT_LIMIT;

        wristMotorConfiguration.CurrentLimits.SupplyCurrentLimitEnable = true;
        wristMotorConfiguration.CurrentLimits.SupplyCurrentLimit =
                WristConstants.SUPPLY_CURRENT_LIMIT;

        wristMotorConfiguration.MotorOutput.Inverted =
                InvertedValue.CounterClockwise_Positive;

        wristMotorConfiguration.MotorOutput.NeutralMode =
                NeutralModeValue.Brake;

        wristMotor.getConfigurator().apply(wristMotorConfiguration);
    }

    @Override
    public void updateInputs(WristInputs inputs) {

        var status = BaseStatusSignal.refreshAll(
                wristMotorStatorCurrent,
                wristMotorSupplyCurrent,
                wristMotorTempCelsius,
                wristPosition,
                wristAppliedVolts,
                wristVelocity
        );

        inputs.wristMotorConnected =
                motorConnectedDebouncer.calculate(status.isOK());

        // Convert motor rotations into wrist mechanism rotations.
        double mechanismRotations =
                wristPosition.getValueAsDouble()
                / WristConstants.GEAR_RATIO;

        inputs.wristPosition =
                Rotation2d.fromRotations(mechanismRotations);

        // Convert motor rotations/sec into wrist radians/sec.
        double mechanismRotationsPerSecond =
                wristVelocity.getValueAsDouble()
                / WristConstants.GEAR_RATIO;

        inputs.wristVelocityRadPerSec =
                Units.rotationsToRadians(mechanismRotationsPerSecond);

        inputs.wristAppliedVolts =
                wristAppliedVolts.getValueAsDouble();

        inputs.wristMotorStatorCurrentAmps =
                wristMotorStatorCurrent.getValueAsDouble();

        inputs.wristMotorSupplyCurrentAmps =
                wristMotorSupplyCurrent.getValueAsDouble();

        inputs.wristMotorTempCelsius =
                wristMotorTempCelsius.getValueAsDouble();
    }

    @Override
    public void setVoltage(double voltage) {

        double limitedVoltage = MathUtil.clamp(
                voltage,
                -WristConstants.MAX_OUTPUT_VOLTS,
                WristConstants.MAX_OUTPUT_VOLTS
        );

        wristMotor.setVoltage(limitedVoltage);
    }
}
