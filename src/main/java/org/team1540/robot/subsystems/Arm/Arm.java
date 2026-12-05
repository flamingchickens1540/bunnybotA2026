package org.team1540.robot.subsystems.Arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.util.LoggedTracer;
import org.team1540.robot.util.LoggedTunableNumber;

/**
 * Subsystem for the pivoting arm, driven by a single TalonFX using Motion Magic position control.
 *
 * <p>Follows the AdvantageKit IO-layer pattern: all hardware access goes through an {@link ArmIO}
 * implementation, and sensor data is logged each loop via {@link ArmIO.ArmIOInputs}. Only one
 * instance may exist; create it with {@link #createReal()}, {@link #createSim()} or
 * {@link #createDummy()}.
 *
 * <p>Angles are mechanism angles (after {@link ArmConstants#ARM_GEAR_RATIO}) and every setpoint is
 * clamped to [{@link ArmConstants#ARM_MIN_ANGLE}, {@link ArmConstants#ARM_MAX_ANGLE}].
 *
 * <p>PID and feedforward gains can be tuned live from the dashboard under {@code Arm/kP},
 * {@code Arm/kI}, {@code Arm/kD}, {@code Arm/kS}, {@code Arm/kV} and {@code Arm/kG}.
 */
public class Arm extends SubsystemBase {
    /** Guards against constructing more than one {@code Arm}. */
    private static boolean hasInstance = false;

    /** Hardware abstraction layer for the arm motor. */
    private final ArmIO io;
    /** Latest sensor readings, refreshed and logged every {@link #periodic()}. */
    private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();
    /** Current target angle of the arm. */
    private Rotation2d setpoint = new Rotation2d();

    /** Dashboard alert raised while the arm motor is disconnected. */
    private final Alert armDisconnectedAlert = new Alert("Arm disconnected", Alert.AlertType.kError);

    /**
     * Preset arm angles used by the {@link org.team1540.robot.subsystems.Superstructure}.
     *
     * <p>Each angle is a {@link LoggedTunableNumber} in degrees, so it can be adjusted from the
     * dashboard under {@code Arm/Setpoints/...} while tuning.
     */
    public enum ArmState {
        // Stow States
        /** Stowed with no game piece. Default 100°. */
        STOW(new LoggedTunableNumber("Arm/Setpoints/Stow", 100)),
        /** Stowed holding a cone picked up normally. Default 100°. */
        STOW_CONE(new LoggedTunableNumber("Arm/Setpoints/StowCone", 100)),
        /** Stowed holding a cone picked up inverted. Default 45°. */
        STOW_CONE_INVERTED(new LoggedTunableNumber("Arm/Setpoints/StowConeInverted", 45)),

        // Intake States
        /** Intaking a cone lying on its side. Default -20°. */
        INTAKE_TIPPED(new LoggedTunableNumber("Arm/Setpoints/IntakeTippedDegrees", 100)),
        /** Intaking a standing cone. Default 0°. */
        INTAKE_UPRIGHT(new LoggedTunableNumber("Arm/Setpoints/IntakeStandingDegrees", 0)),
        /** Intaking a standing cone from the inverted side. Default 0°. */
        INTAKE_UPRIGHT_INVERTED(new LoggedTunableNumber("Arm/Setpoints/IntakeStandingInvertedDegrees", 45)),

        // Score States
        /** Scoring a cone held normally. Default 0°. */
        SCORE_NORMAL(new LoggedTunableNumber("Arm/Setpoints/IntakeStandingDegrees", 0)),
        /** Scoring a cone held inverted. Default 0°. */
        SCORE_INVERTED(new LoggedTunableNumber("Arm/Setpoints/IntakeStandingInvertedDegrees", 0));

        /** Supplies this state's target angle, in degrees. */
        private final DoubleSupplier positionDegrees;

        /**
         * Creates an arm state.
         *
         * @param positionDegrees supplier of the target angle, in degrees
         */
        ArmState(DoubleSupplier positionDegrees) {
            this.positionDegrees = positionDegrees;
        }

        /**
         * Returns the current target angle of this state.
         *
         * @return the target arm angle, re-read from its tunable value on every call
         */
        public Rotation2d position() {
            return Rotation2d.fromDegrees(positionDegrees.getAsDouble());
        }
    }

    /** Tunable proportional gain. */
    private final LoggedTunableNumber kP = new LoggedTunableNumber("Arm/kP", ArmConstants.ARM_KP);
    /** Tunable integral gain. */
    private final LoggedTunableNumber kI = new LoggedTunableNumber("Arm/kI", ArmConstants.ARM_KI);
    /** Tunable derivative gain. */
    private final LoggedTunableNumber kD = new LoggedTunableNumber("Arm/kD", ArmConstants.ARM_KD);
    /** Tunable gravity feedforward, in volts. */
    private final LoggedTunableNumber kG = new LoggedTunableNumber("Arm/kG", ArmConstants.ARM_KG);
    /** Tunable static-friction feedforward, in volts. */
    private final LoggedTunableNumber kS = new LoggedTunableNumber("Arm/kS", ArmConstants.ARM_KS);
    /** Tunable velocity feedforward, in volts per rotation/s. */
    private final LoggedTunableNumber kV = new LoggedTunableNumber("Arm/kV", ArmConstants.ARM_KV);

    /**
     * Trapezoid profile with the same limits as the motor's Motion Magic config. It is only used
     * to estimate {@link #timeToSetpoint()}.
     */
    private TrapezoidProfile trapezoidProfile = new TrapezoidProfile(
            new TrapezoidProfile.Constraints(ArmConstants.ARM_CRUISE_VELOCITY_RPS, ArmConstants.ARM_ACCELERATION_RPS2));

    /**
     * Creates the arm. Use one of the static factories instead of calling this directly.
     *
     * @param armIO the IO implementation to drive
     * @throws IllegalStateException if an {@code Arm} has already been created
     */
    private Arm(ArmIO armIO) {
        if (hasInstance) throw new IllegalStateException("Instance already exists");
        hasInstance = true;
        io = armIO;
    }

    /**
     * Runs once per scheduler loop.
     *
     * <p>Refreshes and logs inputs. If a tunable gain changed on the dashboard, it sends the new PID
     * or feedforward gains to the motor. It also updates the disconnected alert and records loop
     * timing.
     */
    @Override
    public void periodic() {

        // Read sensors and log them
        LoggedTracer.reset();
        io.updateInputs(inputs);
        Logger.processInputs("Arm", inputs);

        // Push new PID/FF gains to the motor if they were changed on the dashboard
        LoggedTunableNumber.ifChanged(hashCode(), () -> io.setArmFF(kS.get(), kV.get(), kG.get()), kS, kV, kG);
        LoggedTunableNumber.ifChanged(hashCode(), () -> io.setArmPID(kP.get(), kI.get(), kD.get()), kP, kI, kD);

        armDisconnectedAlert.set(!inputs.armConnected);

        // Record how long this subsystem's periodic took
        LoggedTracer.record("Arm");
    }

    /** Keeps driving the arm toward its current setpoint. Same as {@link #moveToSetpoint()}. */
    public void holdPosition() {
        moveToSetpoint();
    }

    /** Sends the current setpoint to the motor as a Motion Magic position request. */
    public void moveToSetpoint() {
        io.moveToPosition(setpoint);
    }

    /**
     * Returns the measured arm angle.
     *
     * @return the arm angle from the last {@link #periodic()} update
     */
    public Rotation2d getPosition() {
        return inputs.armPosition;
    }

    /**
     * Sets the motor's neutral mode.
     *
     * @param isBrakeMode {@code true} for brake mode, {@code false} for coast mode
     */
    public void setBrakeMode(boolean isBrakeMode) {
        io.setBrakeMode(isBrakeMode);
    }

    /**
     * Checks whether the arm is within {@link ArmConstants#ARM_ERROR_TOLERANCE} of its setpoint.
     * Logged as {@code Arm/AtSetpoint}.
     *
     * @return {@code true} if the arm is at its setpoint
     */
    @AutoLogOutput(key = "Arm/AtSetpoint")
    public boolean isAtSetpoint() {
        return MathUtil.isNear(
                setpoint.getRotations(), getPosition().getRotations(), ArmConstants.ARM_ERROR_TOLERANCE.getRotations());
    }

    /**
     * Returns the current target angle. Logged as {@code Arm/Setpoint}.
     *
     * @return the arm setpoint
     */
    @AutoLogOutput(key = "Arm/Setpoint")
    public Rotation2d getSetpoint() {
        return setpoint;
    }

    /**
     * Estimates how long the arm needs to reach its current setpoint. Logged as
     * {@code Arm/TimeToSetpoint}.
     *
     * @return estimated time in seconds, or {@code 0} if already at the setpoint
     * @see #timeToSetpoint(Rotation2d)
     */
    @AutoLogOutput(key = "Arm/TimeToSetpoint")
    public double timeToSetpoint() {
        return isAtSetpoint() ? 0 : timeToSetpoint(getSetpoint());
    }

    /**
     * Estimates how long the arm needs to reach a given angle.
     *
     * <p>Uses a trapezoid profile that starts from the current position and velocity and ends at
     * rest at {@code setpoint}.
     *
     * @param setpoint the target angle
     * @return estimated time in seconds
     */
    public double timeToSetpoint(Rotation2d setpoint) {
        trapezoidProfile.calculate(
                0,
                new TrapezoidProfile.State(getPosition().getRotations(), inputs.armMotorVelocityRPS),
                new TrapezoidProfile.State(setpoint.getRotations(), 0));
        return trapezoidProfile.totalTime();
    }

    /**
     * Creates a command that moves the arm to an absolute angle.
     *
     * <p>The target is clamped to [{@link ArmConstants#ARM_MIN_ANGLE},
     * {@link ArmConstants#ARM_MAX_ANGLE}]. The command requires this subsystem and ends once
     * {@link #isAtSetpoint()} is true.
     *
     * @param position the target arm angle
     * @return the move command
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
     * Creates a command that moves the arm by an offset from its current setpoint.
     *
     * <p>The new target is clamped to [{@link ArmConstants#ARM_MIN_ANGLE},
     * {@link ArmConstants#ARM_MAX_ANGLE}]. The command requires this subsystem and ends once
     * {@link #isAtSetpoint()} is true.
     *
     * @param amount the angle to add to the current setpoint; positive values move the arm in the
     *     positive direction
     * @return the move command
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
     * Creates a command that moves the arm to a preset {@link ArmState}.
     *
     * <p>The state's angle is read once, when this method is called.
     *
     * @param state the preset to move to
     * @return the move command
     * @see #commandMoveToPosition(Rotation2d)
     */
    public Command commandMoveToState(ArmState state) {
        return commandMoveToPosition(state.position());
    }

    /**
     * Creates a command that sets the motor's encoder reading to a known angle without moving the
     * arm. It does not require this subsystem.
     *
     * @param position the angle the arm is currently at
     * @return a one-shot command
     */
    public Command zeroMotorPosition(Rotation2d position) {
        return Commands.runOnce(() -> io.zeroToPosition(position));
    }

    /**
     * Creates a command that zeroes the arm against its hard stop.
     *
     * <p>Drives the arm at -4 V until supply current reaches 60 A, which means it has stalled on the
     * hard stop. It then sets the encoder to -90°.
     *
     * @return the zeroing command
     */
    public Command performZeroingSequence() {
        return Commands.run(() -> {
                    io.setArmVoltage(-8);
                })
                .until(() -> Commands.waitSeconds(0.5).isFinished())
                .andThen(Commands.waitUntil(() -> Math.abs(inputs.armStatorCurrentAmps) > 40))
                .andThen((zeroMotorPosition(Rotation2d.kZero)))
                .andThen(() -> io.setArmVoltage(0));
        //
        //    until(() -> this.inputs.armSupplyCurrentAmps >= 40)
        //                .andThen(zeroMotorPosition(Rotation2d.fromDegrees(-90)));

    }

    /**
     * Creates the arm backed by real hardware ({@link ArmIOTalonFX}).
     *
     * @return the arm
     * @throws IllegalStateException if an {@code Arm} already exists
     */
    public static Arm createReal() {
        return new Arm(new ArmIOTalonFX());
    }

    /**
     * Creates an arm with a no-op IO layer, for replay or for robots without an arm.
     *
     * @return the arm
     * @throws IllegalStateException if an {@code Arm} already exists
     */
    public static Arm createDummy() {
        return new Arm(new ArmIO() {});
    }

    /**
     * Creates the arm for simulation. It currently uses a no-op IO layer, the same as
     * {@link #createDummy()}.
     *
     * @return the arm
     * @throws IllegalStateException if an {@code Arm} already exists
     */
    public static Arm createSim() {
        return new Arm(new ArmIO() {});
    }
}
