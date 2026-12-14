package org.team1540.robot.subsystems.elevator;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.*;

/**
 * Elevator IO for two TalonFX motors. The right motor runs Motion Magic (FOC) and the left motor
 * follows it, spinning the opposite way. Both motors get the same config.
 */
public class ElevatorIOTalonFX implements ElevatorIO {
    private final TalonFX rightMotorLeader = new TalonFX(ElevatorConstants.RIGHT_MOTOR_CAN_ID);
    private final TalonFX leftMotorFollower = new TalonFX(ElevatorConstants.LEFT_MOTOR_CAN_ID);

    private final StatusSignal<Temperature> leaderTempCelsius = rightMotorLeader.getDeviceTemp();
    private final StatusSignal<Current> leaderCurrent = rightMotorLeader.getSupplyCurrent();
    private final StatusSignal<Current> leaderStatorCurrent = rightMotorLeader.getStatorCurrent();
    private final StatusSignal<AngularVelocity> leaderVelocity = rightMotorLeader.getVelocity();
    private final StatusSignal<Voltage> leaderVolts = rightMotorLeader.getMotorVoltage();
    private final StatusSignal<Angle> leaderPosition = rightMotorLeader.getPosition();

    private final StatusSignal<Temperature> followerTempCelsius = leftMotorFollower.getDeviceTemp();
    private final StatusSignal<Current> followerCurrent = leftMotorFollower.getSupplyCurrent();
    private final StatusSignal<Current> followerStatorCurrent = leftMotorFollower.getStatorCurrent();
    private final StatusSignal<AngularVelocity> followerVelocity = leftMotorFollower.getVelocity();
    private final StatusSignal<Voltage> followerVolts = leftMotorFollower.getMotorVoltage();

    private final Follower follower = new Follower(ElevatorConstants.RIGHT_MOTOR_CAN_ID, MotorAlignmentValue.Opposed);
    private final MotionMagicVoltage positionControl = new MotionMagicVoltage(0).withEnableFOC(true);
    private final Debouncer leaderDebouncer = new Debouncer(0.5);
    private final Debouncer followerDebouncer = new Debouncer(0.5);
    TalonFXConfiguration configs;

    public ElevatorIOTalonFX() {
        configs = new TalonFXConfiguration();
        configs.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        configs.Feedback.SensorToMechanismRatio = ElevatorConstants.MOTOR_ROTS_PER_METER;
        configs.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        configs.CurrentLimits.SupplyCurrentLimit = 60;
        configs.CurrentLimits.SupplyCurrentLimitEnable = true;
        configs.CurrentLimits.SupplyCurrentLowerLimit = 40;
        configs.CurrentLimits.SupplyCurrentLowerTime = 1.5;
        configs.Slot0.kP = ElevatorConstants.KP;
        configs.Slot0.kI = ElevatorConstants.KI;
        configs.Slot0.kD = ElevatorConstants.KD;
        configs.Slot0.kG = ElevatorConstants.KG;
        configs.Slot0.kV = ElevatorConstants.KV;
        configs.Slot0.kS = ElevatorConstants.KS;
        configs.Slot0.kA = ElevatorConstants.KA;
        configs.MotionMagic.MotionMagicCruiseVelocity = ElevatorConstants.CRUISE_VELOCITY_MPS;
        configs.MotionMagic.MotionMagicAcceleration = ElevatorConstants.MAXIMUM_ACCELERATION_MPS2;
        rightMotorLeader.getConfigurator().apply(configs);
        leftMotorFollower.getConfigurator().apply(configs);
        leftMotorFollower.optimizeBusUtilization();
        rightMotorLeader.optimizeBusUtilization();
        leftMotorFollower.setControl(follower);
        StatusSignal.setUpdateFrequencyForAll(
                50,
                leaderCurrent,
                leaderStatorCurrent,
                leaderPosition,
                leaderVelocity,
                leaderTempCelsius,
                leaderVolts,
                followerCurrent,
                followerStatorCurrent,
                followerVelocity,
                followerTempCelsius,
                followerVolts);
    }

    @Override
    public void updateInputs(ElevatorIOInputs inputs) {

        inputs.leftConnected = BaseStatusSignal.refreshAll(
                        followerTempCelsius, followerCurrent, followerStatorCurrent, followerVelocity)
                .isOK();
        inputs.rightConnected = BaseStatusSignal.refreshAll(
                        leaderTempCelsius, leaderCurrent, leaderStatorCurrent, leaderVelocity, leaderPosition)
                .isOK();
        inputs.leftConnected = leaderDebouncer.calculate(inputs.leftConnected);
        inputs.rightConnected = followerDebouncer.calculate(inputs.rightConnected);

        inputs.leftStatorCurrentAmps = followerStatorCurrent.getValueAsDouble();
        inputs.rightStatorCurrentAmps = leaderStatorCurrent.getValueAsDouble();

        inputs.leftTempCelsius = followerTempCelsius.getValueAsDouble();
        inputs.rightTempCelsius = leaderTempCelsius.getValueAsDouble();

        inputs.leftVelocityMPS = followerVelocity.getValueAsDouble();
        inputs.rightVelocityMPS = leaderVelocity.getValueAsDouble();

        inputs.leftSupplyCurrentAmps = followerCurrent.getValueAsDouble();
        inputs.rightSupplyCurrentAmps = leaderCurrent.getValueAsDouble();

        inputs.leftAppliedVolts = followerVolts.getValueAsDouble();
        inputs.rightAppliedVolts = leaderVolts.getValueAsDouble();

        inputs.rightPositionMeters = leaderPosition.getValueAsDouble();
    }

    @Override
    public void moveTo(double position) {
        rightMotorLeader.setControl(positionControl.withPosition(position));
        leftMotorFollower.setControl(follower);
    }

    @Override
    public void resetPosition(double height) {
        rightMotorLeader.setPosition(height);
        leftMotorFollower.setPosition(height);
    }

    @Override
    public void setVoltage(double volts) {
        rightMotorLeader.setVoltage(volts);
        leftMotorFollower.setControl(follower);
    }

    @Override
    public void setBrakeMode(boolean brakeMode) {
        if (brakeMode) {
            configs.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        } else {
            configs.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        }
        rightMotorLeader.getConfigurator().apply(configs);
        leftMotorFollower.getConfigurator().apply(configs);
    }

    @Override
    public void configPID(double kP, double kI, double kD) {
        configs.Slot0.kP = kP;
        configs.Slot0.kI = kI;
        configs.Slot0.kD = kD;
        rightMotorLeader.getConfigurator().apply(configs);
        leftMotorFollower.getConfigurator().apply(configs);
    }

    @Override
    public void configFF(double kG, double kV, double kS, double kA) {
        configs.Slot0.kG = kG;
        configs.Slot0.kV = kV;
        configs.Slot0.kS = kS;
        configs.Slot0.kA = kA;
        rightMotorLeader.getConfigurator().apply(configs);
        leftMotorFollower.getConfigurator().apply(configs);
    }
}
