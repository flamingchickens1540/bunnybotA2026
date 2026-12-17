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

    public void setPosition(double positionMeters) {
        positionMeters = MathUtil.clamp(positionMeters, MIN_HEIGHT_METERS, MAX_HEIGHT_METERS);
        setpoint = positionMeters;
    }

    public void stop() {
        io.setVoltage(0.0);
    }

    @AutoLogOutput(key = "Elevator/SetpointMeters")
    public double getSetpoint() {
        return setpoint;
    }

    @AutoLogOutput(key = "Elevator/IsAtSetpoint")
    public boolean isAtSetpoint() {
        return MathUtil.isNear(setpoint, inputs.rightPositionMeters, POSITION_TOLERANCE_METERS);
    }

    public double getPosition() {
        return inputs.rightPositionMeters;
    }

    public void setVoltage(double volts) {
        io.setVoltage(volts);
    }

    public Command setVoltageCommand(DoubleSupplier volts) {
        return Commands.run(
                        () -> {
                            setVoltage(volts.getAsDouble());
                        },
                        this)
                .finallyDo(() -> setVoltage(0));
    }

    public void moveTo() {
        io.moveTo(setpoint);
    }

    public Command resetPosition(double height) {
        return Commands.runOnce(
                () -> {
                    io.resetPosition(height);
                },
                this);
    }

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

    public Command goToSetpoint(double positionMeters) {
        return Commands.run(
                        () -> {
                            setpoint = MathUtil.clamp(positionMeters, MIN_HEIGHT_METERS, MAX_HEIGHT_METERS);
                            io.moveTo(setpoint);
                        },
                        this)
                .until(this::isAtSetpoint);
    }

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

    public static Elevator createReal() {
        return new Elevator(new ElevatorIOTalonFX());
    }
}
