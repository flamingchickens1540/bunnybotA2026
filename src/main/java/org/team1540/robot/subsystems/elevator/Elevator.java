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

/** Two-motor linear elevator driven by Motion Magic. Positions are in meters. */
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

    public Elevator(ElevatorIOTalonFX elevatorIO) {
        if (hasInstance) throw new IllegalStateException("Instance of elevator already exists");
        hasInstance = true;
        this.io = elevatorIO;
    }

    /** @param positionMeters new setpoint, clamped to the height limits */
    public void setPosition(double positionMeters) {
        positionMeters = MathUtil.clamp(positionMeters, MIN_HEIGHT_METERS, MAX_HEIGHT_METERS);
        setpoint = positionMeters;
    }

    /** Stops both motors. */
    public void stop() {
        io.setVoltage(0.0);
    }

    /** @return current target height in meters */
    @AutoLogOutput(key = "Elevator/SetpointMeters")
    public double getSetpoint() {
        return setpoint;
    }

    /** @return true if the elevator is within tolerance of its setpoint */
    @AutoLogOutput(key = "Elevator/IsAtSetpoint")
    public boolean isAtSetpoint() {
        return MathUtil.isNear(setpoint, inputs.rightPositionMeters, POSITION_TOLERANCE_METERS);
    }

    public double getPosition() {
        return inputs.rightPositionMeters;
    }

    /** @param volts open-loop voltage to apply */
    public void setVoltage(double volts) {
        io.setVoltage(volts);
    }

    /** Applies open-loop voltage while scheduled, then stops. */
    public Command setVoltageCommand(DoubleSupplier volts) {
        return Commands.run(
                        () -> {
                            setVoltage(volts.getAsDouble());
                        },
                        this)
                .finallyDo(() -> setVoltage(0));
    }

    /** Commands the motors toward the stored setpoint. */
    public void moveTo() {
        io.moveTo(setpoint);
    }

    /** @param height height in meters to set the encoders to */
    public Command resetPosition(double height) {
        return Commands.runOnce(
                () -> {
                    io.resetPosition(height);
                },
                this);
    }

    /** Drives down until the motors stall on the bottom stop, then zeros the encoders. */
    public Command performZeroOperation() {
        return Commands.runOnce(
                        () -> {
                            io.setVoltage(-3);
                        },
                        this)
                .andThen(Commands.waitSeconds(0.3))
                .andThen(Commands.waitUntil(() ->
                        Math.abs(inputs.rightStatorCurrentAmps) > 40 || Math.abs(inputs.leftStatorCurrentAmps) > 40))
                .andThen(resetPosition(0))
                .finallyDo(() -> io.setVoltage(0));
    }

    /**
     * Moves to an absolute height (clamped to limits); ends at the setpoint.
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
     * Moves by an offset from the current setpoint (clamped to limits); ends at the setpoint.
     *
     * @param amount meters to add to the setpoint
     */
    public Command commandMoveRelative(double amount) {
        return Commands.runOnce(
                        () -> setpoint = MathUtil.clamp(amount + setpoint, MIN_HEIGHT_METERS, MAX_HEIGHT_METERS), this)
                .andThen(Commands.run(this::moveTo, this))
                .until(this::isAtSetpoint);
    }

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

    /** @return an elevator backed by real TalonFX hardware */
    public static Elevator createReal() {
        return new Elevator(new ElevatorIOTalonFX());
    }
}
