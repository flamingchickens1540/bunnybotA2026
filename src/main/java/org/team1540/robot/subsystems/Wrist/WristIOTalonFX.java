package org.team1540.robot.subsystems.Wrist;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.*;

class WristIOTalonFX implements WristIO {
    private final TalonFX wristTalonFX = new TalonFX(WristConstants.WRIST_MOTOR_ID);

    private final StatusSignal<Current> wristStatorCurrent = wristTalonFX.getStatorCurrent();
    private final StatusSignal<Current> wristSupplyCurrent = wristTalonFX.getSupplyCurrent();
    private final StatusSignal<Voltage> wristAppliedVoltage = wristTalonFX.getMotorVoltage();
    private final StatusSignal<Angle> wristPosition = wristTalonFX.getPosition();
    private final StatusSignal<Temperature> wristMotorTemp = wristTalonFX.getDeviceTemp();
    private final StatusSignal<AngularVelocity> wristVelocity = wristTalonFX.getVelocity();
    private final StatusSignal<Double> wristPIDError = wristTalonFX.getClosedLoopError();

    private final TalonFXConfiguration wristTalonFXconfig = new TalonFXConfiguration();
    private final Slot0Configs wristGains = wristTalonFXconfig.Slot0;
    private final MotionMagicVoltage wristPositionReq =
            new MotionMagicVoltage(0).withEnableFOC(true).withSlot(0);
    private final VoltageOut wristVoltageReq = new VoltageOut(0);

    private final Debouncer wristConnectedDebounce = new Debouncer(0.5);

    WristIOTalonFX() {
        wristGains.kP = WristConstants.WRIST_KP;
        wristGains.kI = WristConstants.WRIST_KI;
        wristGains.kD = WristConstants.WRIST_KD;
        wristGains.kS = WristConstants.WRIST_KS;
        wristGains.kV = WristConstants.WRIST_KV;
        wristGains.kG = WristConstants.WRIST_KG;
        wristGains.GravityType = GravityTypeValue.Arm_Cosine;

        wristTalonFXconfig.Feedback.SensorToMechanismRatio = WristConstants.WRIST_GEAR_RATIO;

        wristTalonFXconfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        wristTalonFXconfig.CurrentLimits.SupplyCurrentLimit = WristConstants.WRIST_SUPPLY_LIMIT_AMPS;
        wristTalonFXconfig.CurrentLimits.SupplyCurrentLowerLimit = WristConstants.WRIST_SUPPLY_LOWER_LIMIT_AMPS;
        wristTalonFXconfig.CurrentLimits.SupplyCurrentLowerTime = WristConstants.WRIST_SUPPLY_LOWER_TIME_S;

        //        wristTalonFXconfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        //        wristTalonFXconfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
        //                WristConstants.WRIST_MAX_ANGLE.getRotations();
        //        wristTalonFXconfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        //        wristTalonFXconfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
        //                WristConstants.WRIST_MIN_ANGLE.getRotations();

        wristTalonFXconfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        wristTalonFXconfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        MotionMagicConfigs motionMagicConfigs = wristTalonFXconfig.MotionMagic;
        motionMagicConfigs.MotionMagicAcceleration = WristConstants.WRIST_ACCELERATION_RPS2;
        motionMagicConfigs.MotionMagicCruiseVelocity = WristConstants.WRIST_CRUISE_VELOCITY_RPS;

        wristTalonFX.getConfigurator().apply(wristTalonFXconfig);

        wristTalonFX.optimizeBusUtilization();
        BaseStatusSignal.setUpdateFrequencyForAll(
                50,
                wristStatorCurrent,
                wristSupplyCurrent,
                wristAppliedVoltage,
                wristPosition,
                wristMotorTemp,
                wristVelocity,
                wristPIDError);
    }

    @Override
    public void setWristPID(double kP, double kI, double kD) {
        Slot0Configs cfgs = wristTalonFXconfig.Slot0;
        wristTalonFX.getConfigurator().refresh(cfgs);
        cfgs.kP = kP;
        cfgs.kI = kI;
        cfgs.kD = kD;
        wristTalonFX.getConfigurator().apply(cfgs);
    }

    @Override
    public void setWristFF(double kS, double kV, double kG) {
        Slot0Configs cfgs = wristTalonFXconfig.Slot0;
        wristTalonFX.getConfigurator().refresh(cfgs);
        cfgs.kS = kS;
        cfgs.kV = kV;
        cfgs.kG = kG;
        wristTalonFX.getConfigurator().apply(cfgs);
    }

    @Override
    public void moveToPosition(Rotation2d rotations) {
        wristTalonFX.setControl(wristPositionReq.withPosition(rotations.getRotations()));
    }

    @Override
    public void setSoftwareLimits(boolean state) {
        wristTalonFXconfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
        wristTalonFXconfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;
        wristTalonFX.getConfigurator().apply(wristTalonFXconfig);
    }

    @Override
    public void setWristVoltage(double voltage) {
        wristTalonFX.setControl(wristVoltageReq.withOutput(voltage));
    }

    @Override
    public void setBrakeMode(boolean isBrakeMode) {
        wristTalonFXconfig.MotorOutput.NeutralMode = isBrakeMode ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    }

    @Override
    public void zeroToPosition(Rotation2d position) {
        wristTalonFX.setPosition(position.getRotations());
    }

    @Override
    public void updateInputs(WristIOInputs inputs) {
        StatusCode wristStatus = BaseStatusSignal.refreshAll(
                wristStatorCurrent,
                wristSupplyCurrent,
                wristAppliedVoltage,
                wristPosition,
                wristMotorTemp,
                wristVelocity,
                wristPIDError);

        inputs.wristConnected = wristConnectedDebounce.calculate(wristStatus.isOK());

        inputs.wristStatorCurrentAmps = wristStatorCurrent.getValueAsDouble();
        inputs.wristSupplyCurrentAmps = wristSupplyCurrent.getValueAsDouble();
        inputs.wristMotorAppliedVolts = wristAppliedVoltage.getValueAsDouble();
        inputs.wristPosition = new Rotation2d(wristPosition.getValue());
        inputs.wristMotorTemp = wristMotorTemp.getValueAsDouble();
        inputs.wristMotorVelocityRPS = wristVelocity.getValueAsDouble();
        inputs.wristPIDError = wristPIDError.getValueAsDouble();
    }
}
