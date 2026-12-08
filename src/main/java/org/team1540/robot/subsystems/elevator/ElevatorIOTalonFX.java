package org.team1540.robot.subsystems.elevator;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.*;

public class ElevatorIOTalonFX implements ElevatorIO {
    private final TalonFX rightMotorLeader = new TalonFX(ElevatorConstants.RIGHT_MOTOR_LEADER_CANID);
    private final TalonFX leftMotorFollower = new TalonFX(ElevatorConstants.LEFT_MOTOR_FOLLOWER_CANID);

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

    private final Follower follower =
            new Follower(ElevatorConstants.RIGHT_MOTOR_LEADER_CANID, MotorAlignmentValue.Opposed);
    private final MotionMagicVoltage positionControl = new MotionMagicVoltage(0);
    private final Debouncer leaderDebouncer = new Debouncer(0.5);
    private final Debouncer followerDebouncer = new Debouncer(0.5);
    TalonFXConfiguration configs;

    public ElevatorIOTalonFX() {
        configs = new TalonFXConfiguration();
        positionControl.withEnableFOC(true);
        configs.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        configs.Feedback.SensorToMechanismRatio = ElevatorConstants.GEAR_RATIO;
        configs.CurrentLimits.SupplyCurrentLimit = 67;
        configs.CurrentLimits.SupplyCurrentLimitEnable = true;
        configs.CurrentLimits.SupplyCurrentLowerLimit = 40;
        configs.CurrentLimits.SupplyCurrentLowerTime = 1.5;
        configs.Slot0.kP = ElevatorConstants.kp;
        configs.Slot0.kI = ElevatorConstants.ki;
        configs.Slot0.kD = ElevatorConstants.kd;
        configs.Slot0.kG = ElevatorConstants.kg;
        configs.Slot0.kV = ElevatorConstants.kv;
        configs.Slot0.kS = ElevatorConstants.ks; // static friction
        configs.Slot0.kA = ElevatorConstants.ka;
        configs.MotionMagic.MotionMagicCruiseVelocity = ElevatorConstants.CRUISE_CONSTANT;
        configs.MotionMagic.MotionMagicAcceleration = ElevatorConstants.MAGIC_ACCELERATION;
        rightMotorLeader.getConfigurator().apply(configs);
        leftMotorFollower.getConfigurator().apply(configs);
        leftMotorFollower.optimizeBusUtilization();
        rightMotorLeader.optimizeBusUtilization();
        leftMotorFollower.setControl(follower);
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
    public void setBrakeMode(boolean brakeMode) { //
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
        configs.Slot0.kS = kS; // static friction
        configs.Slot0.kA = kA;
        rightMotorLeader.getConfigurator().apply(configs);
        leftMotorFollower.getConfigurator().apply(configs);
    }
}
