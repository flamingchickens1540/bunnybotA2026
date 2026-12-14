package org.team1540.robot.subsystems.elevator;

import static org.team1540.robot.subsystems.elevator.ElevatorConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.util.LoggedTracer;
import org.team1540.robot.util.LoggedTunableNumber;

/**
 * Two-motor elevator that lifts the arm, driven by Motion Magic. Heights are in meters, with 0 at
 * the bottom stop.
 *
 * <p>There is no absolute sensor, so run {@link #performZeroOperation()} after every power-on.
 * Motors are stopped whenever the robot is disabled. Gains can be changed live under
 * "Tuning/Elevator" when tuning mode is on. Only one instance may exist.
 */
public class Elevator extends SubsystemBase {

    private static boolean hasInstance;

    private final LoggedTunableNumber kP = new LoggedTunableNumber("Elevator/kP", KP);
    private final LoggedTunableNumber kI = new LoggedTunableNumber("Elevator/kI", KI);
    private final LoggedTunableNumber kD = new LoggedTunableNumber("Elevator/kD", KD);
    private final LoggedTunableNumber kS = new LoggedTunableNumber("Elevator/kS", KS);
    private final LoggedTunableNumber kV = new LoggedTunableNumber("Elevator/kV", KV);
    private final LoggedTunableNumber kG = new LoggedTunableNumber("Elevator/kG", KG);
    private final LoggedTunableNumber kA = new LoggedTunableNumber("Elevator/kA", KA);

    private final Alert leaderDisconnectedAlert = new Alert("Elevator leader disconnected", Alert.AlertType.kError);
    private final Alert followerDisconnectedAlert = new Alert("Elevator follower disconnected", Alert.AlertType.kError);

    private final ElevatorIO io;
    private double setpoint;
    private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();

    /**
     * Prefer {@link #createReal()}.
     *
     * @throws IllegalStateException if an elevator already exists
     */
    public Elevator(ElevatorIOTalonFX elevatorIO) {
        if (hasInstance) throw new IllegalStateException("Instance of elevator already exists");
        hasInstance = true;
        this.io = elevatorIO;
    }

    /**
     * Stores a new setpoint, clamped to the height limits. Does not move anything; call
     * {@link #moveTo()} or use {@link #goToSetpoint(double)}.
     *
     * @param positionMeters new setpoint in meters
     */
    public void setPosition(double positionMeters) {
        positionMeters = MathUtil.clamp(positionMeters, MIN_HEIGHT_METERS, MAX_HEIGHT_METERS);
        setpoint = positionMeters;
    }

    /** Sets both motors to 0 V. */
    public void stop() {
        io.setVoltage(0.0);
    }

    /** @return current target height in meters */
    @AutoLogOutput(key = "Elevator/SetpointMeters")
    public double getSetpoint() {
        return setpoint;
    }

    /** @return true if the measured height is within {@code POSITION_TOLERANCE_METERS} of the setpoint */
    @AutoLogOutput(key = "Elevator/IsAtSetpoint")
    public boolean isAtSetpoint() {
        return MathUtil.isNear(setpoint, inputs.rightPositionMeters, POSITION_TOLERANCE_METERS);
    }

    /** @return measured height in meters, from the right (leader) motor */
    public double getPosition() {
        return inputs.rightPositionMeters;
    }

    /** @param volts open-loop voltage to apply */
    public void setVoltage(double volts) {
        io.setVoltage(volts);
    }

    /**
     * Runs open-loop at the supplied voltage while scheduled, then sets 0 V. Useful for testing.
     *
     * @param volts voltage, read every loop
     */
    public Command setVoltageCommand(DoubleSupplier volts) {
        return Commands.run(
                        () -> {
                            setVoltage(volts.getAsDouble());
                        },
                        this)
                .finallyDo(() -> setVoltage(0));
    }

    /** Sends the stored setpoint to the motor controller. */
    public void moveTo() {
        io.moveTo(setpoint);
    }

    /**
     * Tells both encoders they are at {@code height} without moving.
     *
     * @param height height in meters
     */
    public Command resetPosition(double height) {
        return Commands.runOnce(
                () -> {
                    io.resetPosition(height);
                },
                this);
    }

    /**
     * Finds the bottom of travel. Drives down at 2 V until either motor's stator current passes 40 A,
     * then sets both encoders to 0. The motors are stopped even if the command is interrupted.
     */
    public Command performZeroOperation() {
        return Commands.runOnce(
                        () -> {
                            io.setVoltage(-2);
                        },
                        this)
                .andThen(Commands.waitSeconds(0.3))
                .andThen(Commands.waitUntil(() ->
                        Math.abs(inputs.rightStatorCurrentAmps) > 40 || Math.abs(inputs.leftStatorCurrentAmps) > 40))
                .andThen(resetPosition(0))
                .finallyDo(() -> io.setVoltage(0));
    }

    /**
     * Moves to a height, clamped to the height limits. Ends once the elevator is at the setpoint, and
     * the motor controller keeps holding it there afterwards.
     *
     * @param positionMeters target height in meters
     */
    public Command goToSetpoint(double positionMeters) {
        return Commands.run(
                        () -> {
                            setpoint = MathUtil.clamp(positionMeters, MIN_HEIGHT_METERS, MAX_HEIGHT_METERS);
                            io.moveTo(setpoint);
                        },
                        this)
                .until(this::isAtSetpoint);
    }

    /**
     * Moves by an offset from the current setpoint (not the measured height), clamped to the limits.
     * Ends once the setpoint is reached.
     *
     * @param amount meters to add to the setpoint
     */
    public Command commandMoveRelative(double amount) {
        return Commands.runOnce(
                        () -> setpoint = MathUtil.clamp(amount + setpoint, MIN_HEIGHT_METERS, MAX_HEIGHT_METERS), this)
                .andThen(Commands.run(this::moveTo, this))
                .until(this::isAtSetpoint);
    }

    /** Reads and logs sensors, stops the motors when disabled, pushes changed gains, and updates alerts. */
    @Override
    public void periodic() {
        LoggedTracer.reset();
        io.updateInputs(inputs);
        Logger.processInputs("Elevator", inputs);

        if (RobotState.isDisabled()) stop();

        LoggedTunableNumber.ifChanged(hashCode(), () -> io.configPID(kP.get(), kI.get(), kD.get()), kP, kI, kD);
        LoggedTunableNumber.ifChanged(
                hashCode(), () -> io.configFF(kG.get(), kV.get(), kS.get(), kA.get()), kG, kV, kS, kA);

        leaderDisconnectedAlert.set(!inputs.rightConnected);
        followerDisconnectedAlert.set(!inputs.leftConnected);

        LoggedTracer.record("Elevator");
    }

    /** @return an elevator using the real TalonFX motors */
    public static Elevator createReal() {
        return new Elevator(new ElevatorIOTalonFX());
    }
}
