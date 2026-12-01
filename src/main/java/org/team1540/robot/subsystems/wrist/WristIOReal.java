package org.team1540.robot.subsystems.wrist;

import org.team1540.robot.subsystems.ExampleSubsystem.ExampleSubsystemConstants;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

public class WristIOReal implements WristIO {

    //check values and fields

    private final TalonFX wristmotor = new TalonFX(ExampleSubsystemConstants.EXAMPLE_MOTOR_ID);

    //position and velocity fields:
    private final StatusSignal<Angle> wristPosition = wristmotor.getPosition();
    private final StatusSignal<AngularVelocity> wristVelocity = wristmotor.getVelocity();
    private final StatusSignal<Voltage> wristAppliedVolts = wristmotor.getMotorVoltage();

    //safety fields
    private final StatusSignal<Current> wristMotorStatorCurrent = wristmotor.getStatorCurrent();
    private final StatusSignal<Current> wristMotorSupplyCurrent = wristmotor.getSupplyCurrent();
    private final StatusSignal<Temperature> wristMotorTempCelsius = wristmotor.getDeviceTemp();

    private final Debouncer motorConnectedDebouncer = new Debouncer(0.5);

    public WristIOReal(){
        TalonFXConfiguration wristmotorConfiguration = new TalonFXConfiguration();
        wristmotorConfiguration.CurrentLimits.StatorCurrentLimitEnable = true;
        wristmotorConfiguration.CurrentLimits.StatorCurrentLimit = 120;
        wristmotorConfiguration.CurrentLimits.SupplyCurrentLimitEnable = true;
        wristmotorConfiguration.CurrentLimits.SupplyCurrentLimit = 40;
        wristmotorConfiguration.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        wristmotorConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        wristmotor.getConfigurator().apply(wristmotorConfiguration);
    }

    @Override
    public void updateInputs(WristInputs inputs) {

        var status = BaseStatusSignal.refreshAll(wristMotorStatorCurrent, 
                                                wristMotorSupplyCurrent, 
                                                wristMotorTempCelsius,
                                                wristPosition,
                                                wristAppliedVolts,
                                                wristVelocity);
    
        inputs.wristMotorConnected = motorConnectedDebouncer.calculate(status.isOK());

        inputs.wristPosition = Rotation2d.fromRotations(wristPosition.getValueAsDouble());
        inputs.wristVelocityRadPerSec = Units.rotationsToRadians(wristVelocity.getValueAsDouble());
        inputs.wristAppliedVolts = wristAppliedVolts.getValueAsDouble();

        inputs.wristMotorStatorCurrentAmps = wristMotorStatorCurrent.getValueAsDouble();
        inputs.wristMotorSupplyCurrentAmps = wristMotorSupplyCurrent.getValueAsDouble();
        inputs.wristMotorTempCelsius = wristMotorTempCelsius.getValueAsDouble();
    }

    @Override
    public void setVoltage(double voltage) {
        wristmotor.setVoltage(voltage);
    }
}
