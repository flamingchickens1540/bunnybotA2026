package org.team1540.robot.subsystems.Arm;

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

/**
 * Real-hardware {@link ArmIO} for a single TalonFX (CAN ID {@link ArmConstants#ARM_MOTOR_ID}).
 *
 * <p>Configuration applied at construction:
 * <ul>
 *   <li>Sensor-to-mechanism ratio of {@link ArmConstants#ARM_GEAR_RATIO}, so every position and
 *       velocity is measured at the arm</li>
 *   <li>Supply current limit of {@link ArmConstants#ARM_SUPPLY_LIMIT_AMPS} A. After
 *       {@link ArmConstants#ARM_SUPPLY_LOWER_TIME_S} s at that limit, the motor drops to
 *       {@link ArmConstants#ARM_SUPPLY_LOWER_LIMIT_AMPS} A</li>
 *   <li>Forward and reverse soft limits at {@link ArmConstants#ARM_MAX_ANGLE} and
 *       {@link ArmConstants#ARM_MIN_ANGLE}</li>
 *   <li>Slot 0 PID and feedforward gains with {@code Arm_Cosine} gravity compensation</li>
 *   <li>Motion Magic cruise velocity and acceleration from {@link ArmConstants}</li>
 *   <li>Counter-clockwise positive, brake mode</li>
 *   <li>Status signals updated at 50 Hz, and every other signal disabled to save CAN bandwidth</li>
 * </ul>
 */
class ArmIOTalonFX implements ArmIO {
    private final TalonFX armTalonFX = new TalonFX(ArmConstants.ARM_MOTOR_ID);

    private final StatusSignal<Current> armStatorCurrent = armTalonFX.getStatorCurrent();
    private final StatusSignal<Current> armSupplyCurrent = armTalonFX.getSupplyCurrent();
    private final StatusSignal<Voltage> armAppliedVoltage = armTalonFX.getMotorVoltage();
    private final StatusSignal<Angle> armPosition = armTalonFX.getPosition();
    private final StatusSignal<Temperature> armMotorTemp = armTalonFX.getDeviceTemp();
    private final StatusSignal<AngularVelocity> armVelocity = armTalonFX.getVelocity();
    private final StatusSignal<Double> armPIDError = armTalonFX.getClosedLoopError();

    private final TalonFXConfiguration armTalonFXconfig = new TalonFXConfiguration();
    private final Slot0Configs armGains = armTalonFXconfig.Slot0;
    private final MotionMagicVoltage armPositionReq = new MotionMagicVoltage(0).withSlot(0);
    private final VoltageOut armVoltageReq = new VoltageOut(0);

    private final Debouncer armConnectedDebounce = new Debouncer(0.5);

    /** Creates the TalonFX and applies the full arm configuration. */
    ArmIOTalonFX() {

        armGains.kP = ArmConstants.ARM_KP;
        armGains.kI = ArmConstants.ARM_KI;
        armGains.kD = ArmConstants.ARM_KD;
        armGains.kS = ArmConstants.ARM_KS;
        armGains.kV = ArmConstants.ARM_KV;
        armGains.kG = ArmConstants.ARM_KG;
        armGains.GravityType = GravityTypeValue.Arm_Cosine;

        // Measure position and velocity at the arm instead of at the motor
        armTalonFXconfig.Feedback.SensorToMechanismRatio = ArmConstants.ARM_GEAR_RATIO;

        // Supply current limits
        armTalonFXconfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        armTalonFXconfig.CurrentLimits.SupplyCurrentLimit = ArmConstants.ARM_SUPPLY_LIMIT_AMPS;
        armTalonFXconfig.CurrentLimits.SupplyCurrentLowerLimit = ArmConstants.ARM_SUPPLY_LOWER_LIMIT_AMPS;
        armTalonFXconfig.CurrentLimits.SupplyCurrentLowerTime = ArmConstants.ARM_SUPPLY_LOWER_TIME_S;

        // Soft limits stop the motor at the min/max arm angles
        armTalonFXconfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        armTalonFXconfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = ArmConstants.ARM_MAX_ANGLE.getRotations();
        armTalonFXconfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        armTalonFXconfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = ArmConstants.ARM_MIN_ANGLE.getRotations();

        armTalonFXconfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        armTalonFXconfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        // Motion Magic profile limits
        MotionMagicConfigs motionMagicConfigs = armTalonFXconfig.MotionMagic;
        motionMagicConfigs.MotionMagicAcceleration = ArmConstants.ARM_ACCELERATION_RPS2;
        motionMagicConfigs.MotionMagicCruiseVelocity = ArmConstants.ARM_CRUISE_VELOCITY_RPS;

        armTalonFX.getConfigurator().apply(armTalonFXconfig);

        // Update logged signals at 50 Hz and turn off all others to save CAN bandwidth
        armTalonFX.optimizeBusUtilization();
        BaseStatusSignal.setUpdateFrequencyForAll(
                50,
                armStatorCurrent,
                armSupplyCurrent,
                armAppliedVoltage,
                armPosition,
                armMotorTemp,
                armVelocity,
                armPIDError);
    }

    /**
     * {@inheritDoc}
     *
     * <p>Reads the current slot 0 config back from the device and writes only the PID gains.
     */
    @Override
    public void setArmPID(double kP, double kI, double kD) {
        Slot0Configs cfgs = armTalonFXconfig.Slot0;
        armTalonFX.getConfigurator().refresh(cfgs);
        cfgs.kP = kP;
        cfgs.kI = kI;
        cfgs.kD = kD;
        armTalonFX.getConfigurator().apply(cfgs);
    }

    /**
     * {@inheritDoc}
     *
     * <p>Reads the current slot 0 config back from the device and writes only the feedforward
     * gains.
     */
    @Override
    public void setArmFF(double kS, double kV, double kG) {
        Slot0Configs cfgs = armTalonFXconfig.Slot0;
        armTalonFX.getConfigurator().refresh(cfgs);
        cfgs.kS = kS;
        cfgs.kV = kV;
        cfgs.kG = kG;
        armTalonFX.getConfigurator().apply(cfgs);
    }

    /**
     * {@inheritDoc}
     *
     * <p>Sends a {@link MotionMagicVoltage} request using slot 0.
     */
    @Override
    public void moveToPosition(Rotation2d rotations) {
        armTalonFX.setControl(armPositionReq.withPosition(rotations.getRotations()));
    }

    @Override
    public void setSoftwareLimits(boolean state) {
        armTalonFXconfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = state;
        armTalonFXconfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = state;
        armTalonFX.getConfigurator().apply(armTalonFXconfig);
    }

    /**
     * {@inheritDoc}
     *
     * <p>Sends a {@link VoltageOut} request.
     */
    @Override
    public void setArmVoltage(double voltage) {
        armTalonFX.setControl(armVoltageReq.withOutput(voltage));
    }

    /**
     * {@inheritDoc}
     *
     * <p><b>Note:</b> this only changes the stored configuration and never applies it to the
     * motor, so it currently has no effect on the hardware.
     */
    @Override
    public void setBrakeMode(boolean isBrakeMode) {
        armTalonFXconfig.MotorOutput.NeutralMode = isBrakeMode ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    }

    /** {@inheritDoc} */
    @Override
    public void zeroToPosition(Rotation2d position) {
        armTalonFX.setPosition(position.getRotations());
    }

    /**
     * {@inheritDoc}
     *
     * <p>Refreshes all status signals in one CAN call. The motor counts as connected if that
     * refresh succeeds, debounced over 0.5 s.
     */
    @Override
    public void updateInputs(ArmIOInputs inputs) {
        StatusCode armStatus = BaseStatusSignal.refreshAll(
                armStatorCurrent,
                armSupplyCurrent,
                armAppliedVoltage,
                armPosition,
                armMotorTemp,
                armVelocity,
                armPIDError);

        inputs.armConnected = armConnectedDebounce.calculate(armStatus.isOK());

        inputs.armStatorCurrentAmps = armStatorCurrent.getValueAsDouble();
        inputs.armSupplyCurrentAmps = armSupplyCurrent.getValueAsDouble();
        inputs.armMotorAppliedVolts = armAppliedVoltage.getValueAsDouble();
        inputs.armPosition = new Rotation2d(armPosition.getValue());
        inputs.armMotorTemp = armMotorTemp.getValueAsDouble();
        inputs.armMotorVelocityRPS = armVelocity.getValueAsDouble();
        inputs.armPIDError = armPIDError.getValueAsDouble();
    }
}
