package org.team1540.robot.subsystems.Arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.util.LoggedTracer;
import org.team1540.robot.util.LoggedTunableNumber;

/**
 * Pivoting arm mounted on the elevator carriage, driven by one TalonFX with Motion Magic. Angles
 * are measured from horizontal, positive up.
 *
 * <p>There is no absolute encoder, so run {@link #performZeroingSequence()} (or
 * {@link org.team1540.robot.subsystems.Superstructure#zeroAll()}) after every power-on. Gains can be
 * changed live under "Tuning/Arm" when tuning mode is on. Only one instance may exist.
 */
public class Arm extends SubsystemBase {
    private static boolean hasInstance = false;

    private final ArmIO io;
    private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();
    private Rotation2d setpoint = new Rotation2d();

    private final Alert armDisconnectedAlert = new Alert("Arm disconnected", Alert.AlertType.kError);

    private final LoggedTunableNumber kP = new LoggedTunableNumber("Arm/kP", ArmConstants.ARM_KP);
    private final LoggedTunableNumber kI = new LoggedTunableNumber("Arm/kI", ArmConstants.ARM_KI);
    private final LoggedTunableNumber kD = new LoggedTunableNumber("Arm/kD", ArmConstants.ARM_KD);
    private final LoggedTunableNumber kG = new LoggedTunableNumber("Arm/kG", ArmConstants.ARM_KG);
    private final LoggedTunableNumber kS = new LoggedTunableNumber("Arm/kS", ArmConstants.ARM_KS);
    private final LoggedTunableNumber kV = new LoggedTunableNumber("Arm/kV", ArmConstants.ARM_KV);

    private TrapezoidProfile trapezoidProfile = new TrapezoidProfile(
            new TrapezoidProfile.Constraints(ArmConstants.ARM_CRUISE_VELOCITY_RPS, ArmConstants.ARM_ACCELERATION_RPS2));

    private Arm(ArmIO armIO) {
        if (hasInstance) throw new IllegalStateException("Instance already exists");
        hasInstance = true;
        io = armIO;
    }

    /** Reads and logs sensors, pushes any changed tunable gains to the motor, and updates alerts. */
    @Override
    public void periodic() {
        LoggedTracer.reset();
        io.updateInputs(inputs);
        Logger.processInputs("Arm", inputs);

        LoggedTunableNumber.ifChanged(hashCode(), () -> io.setArmFF(kS.get(), kV.get(), kG.get()), kS, kV, kG);
        LoggedTunableNumber.ifChanged(hashCode(), () -> io.setArmPID(kP.get(), kI.get(), kD.get()), kP, kI, kD);

        armDisconnectedAlert.set(!inputs.armConnected);

        LoggedTracer.record("Arm");
    }

    /** Keeps driving the arm toward its current setpoint. Same as {@link #moveToSetpoint()}. */
    public void holdPosition() {
        moveToSetpoint();
    }

    /** Sends the stored setpoint to the motor controller. */
    public void moveToSetpoint() {
        io.moveToPosition(setpoint);
    }

    /** @return measured arm angle */
    public Rotation2d getPosition() {
        return inputs.armPosition;
    }

    /** @param isBrakeMode true for brake, false for coast */
    public void setBrakeMode(boolean isBrakeMode) {
        io.setBrakeMode(isBrakeMode);
    }

    /** @return true if the arm is within {@code ARM_ERROR_TOLERANCE} of its setpoint */
    @AutoLogOutput(key = "Arm/AtSetpoint")
    public boolean isAtSetpoint() {
        return MathUtil.isNear(
                setpoint.getRotations(), getPosition().getRotations(), ArmConstants.ARM_ERROR_TOLERANCE.getRotations());
    }

    /** @return current target angle */
    @AutoLogOutput(key = "Arm/Setpoint")
    public Rotation2d getSetpoint() {
        return setpoint;
    }

    /**
     * @return estimated seconds to reach the current setpoint using the Motion Magic limits, or 0 if
     *     already there
     */
    @AutoLogOutput(key = "Arm/TimeToSetpoint")
    public double timeToSetpoint() {
        return isAtSetpoint() ? 0 : timeToSetpoint(getSetpoint());
    }

    /**
     * @param setpoint target angle
     * @return estimated seconds to reach the target from the current state
     */
    public double timeToSetpoint(Rotation2d setpoint) {
        trapezoidProfile.calculate(
                0,
                new TrapezoidProfile.State(getPosition().getRotations(), inputs.armMotorVelocityRPS),
                new TrapezoidProfile.State(setpoint.getRotations(), 0));
        return trapezoidProfile.totalTime();
    }

    /**
     * Moves to an angle, clamped to {@code ARM_MIN_ANGLE} and {@code ARM_MAX_ANGLE}. Ends once the
     * arm is at the setpoint, and the motor controller keeps holding it there afterwards.
     *
     * @param position target angle
     */
    public Command commandMoveToPosition(Rotation2d position) {
        return Commands.run(
                        () -> {
                            setpoint = Rotation2d.fromRotations(MathUtil.clamp(
                                    position.getRotations(),
                                    ArmConstants.ARM_MIN_ANGLE.getRotations(),
                                    ArmConstants.ARM_MAX_ANGLE.getRotations()));
                            moveToSetpoint();
                        },
                        this)
                .until(this::isAtSetpoint);
    }

    /**
     * Moves by an offset from the current setpoint (not the measured angle), clamped to the limits.
     * Ends once the setpoint is reached.
     *
     * @param amount angle to add to the setpoint
     */
    public Command commandMoveRelative(Rotation2d amount) {
        return Commands.runOnce(
                        () -> setpoint = Rotation2d.fromRotations(MathUtil.clamp(
                                amount.getRotations() + setpoint.getRotations(),
                                ArmConstants.ARM_MIN_ANGLE.getRotations(),
                                ArmConstants.ARM_MAX_ANGLE.getRotations())),
                        this)
                .andThen(Commands.run(this::moveToSetpoint, this))
                .until(this::isAtSetpoint);
    }

    /**
     * Tells the encoder it is at {@code position} without moving. Has no requirements, so it can run
     * inside other commands.
     *
     * @param position angle to set the encoder to
     */
    public Command zeroMotorPosition(Rotation2d position) {
        return Commands.runOnce(() -> io.zeroToPosition(position));
    }

    /**
     * Finds the arm's position from its upper hard stop. Turns off soft limits, drives up at 2 V until
     * stator current passes 40 A, then sets the encoder to {@code ZERO_ACTUAL_VALUE}. The motor is
     * stopped and soft limits come back on even if the command is interrupted.
     *
     * <p>Note: the setpoint is set to 0° afterwards, but nothing moves there until another command
     * runs.
     */
    public Command performZeroingSequence() {
        return Commands.runOnce(
                        () -> {
                            // Soft limits would stop the arm before the hard stop if the encoder is off
                            io.setSoftwareLimits(false);
                            io.setArmVoltage(2);
                        },
                        this)
                // Skip the startup current spike, then wait for the stall against the hard stop
                .andThen(Commands.waitSeconds(0.3))
                .andThen(Commands.waitUntil(() -> Math.abs(inputs.armStatorCurrentAmps) > 40))
                .andThen(zeroMotorPosition(Rotation2d.fromDegrees(ArmConstants.ZERO_ACTUAL_VALUE.getDegrees())))
                .andThen(Commands.runOnce(() -> setpoint = Rotation2d.kZero))
                // Runs even if interrupted so the arm never keeps pushing into the hard stop
                .finallyDo(() -> {
                    io.setArmVoltage(0);
                    io.setSoftwareLimits(true);
                });
    }

    /** @return an arm using the real TalonFX */
    public static Arm createReal() {
        return new Arm(new ArmIOTalonFX());
    }

    /** @return an arm with no hardware, for running without one */
    public static Arm createDummy() {
        return new Arm(new ArmIO() {});
    }

    /** @return an arm for simulation. No physics yet, so it behaves like the dummy. */
    public static Arm createSim() {
        return new Arm(new ArmIO() {});
    }
}
