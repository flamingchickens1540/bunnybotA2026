package org.team1540.robot.subsystems.Intake;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.util.LoggedTracer;

public class Intake extends SubsystemBase {

    public enum IntakeState {
        HOLD_NORMAL(IntakeConstants.holdVolts),
        HOLD_TIPPED(-IntakeConstants.holdVolts),
        INTAKE_NORMAL(IntakeConstants.intakeVolts),
        INTAKE_TIPPED(-IntakeConstants.intakeVolts),
        OUTTAKE_NORMAL(IntakeConstants.outtakeVolts),
        OUTTAKE_TIPPED(-IntakeConstants.outtakeVolts),
        STILL(0);

        public final double volts;

        IntakeState(double holdVolts) {
            this.volts = holdVolts;
        }
    }

    private static boolean hasInstance = false;
    private final IntakeIO io;

    private IntakeState currentState = IntakeState.STILL;

    private Debouncer coneDebounce = new Debouncer(0.4);

    private IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
    private final Alert alertIntakeDisconnected = new Alert("Intake disconnected", Alert.AlertType.kError);

    private Intake(IntakeIO intakeIO) {
        if (hasInstance) throw new IllegalStateException("There is already an intake instance");
        hasInstance = true;
        io = intakeIO;
    }

    @Override
    public void periodic() {
        LoggedTracer.reset();
        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);

        alertIntakeDisconnected.set(!inputs.intakeConnected);

        LoggedTracer.record("Intake");
    }

    public Command intakeNormal() {
        return doState(IntakeState.INTAKE_NORMAL)
                .andThen(Commands.waitSeconds(0.5))
                .andThen(
                        Commands.waitUntil(() -> coneDebounce.calculate(Math.abs(inputs.intakeStatorCurrentAmps) > 25)))
                .andThen(Commands.waitSeconds(0.3))
                .andThen(doState(IntakeState.HOLD_NORMAL));
    }
    // 95 70
    // elev up
    public Command intakeTipped() {
        return doState(IntakeState.INTAKE_TIPPED)
                .andThen(Commands.waitSeconds(0.5))
                .andThen(
                        Commands.waitUntil(() -> coneDebounce.calculate(Math.abs(inputs.intakeStatorCurrentAmps) > 25)))
                .andThen(Commands.waitSeconds(0.3))
                .andThen(doState(IntakeState.HOLD_TIPPED));
    }

    public Command dropNormal() {
        return doState(IntakeState.OUTTAKE_NORMAL)
                .andThen(Commands.waitSeconds(0.2))
                .andThen(Commands.waitUntil(() -> Math.abs(inputs.intakeStatorCurrentAmps) < 15))
                .andThen(doState(IntakeState.STILL));
    }

    public Command dropTipped() {
        return doState(IntakeState.OUTTAKE_TIPPED)
                .andThen(Commands.waitSeconds(0.2))
                .andThen(Commands.waitUntil(() -> Math.abs(inputs.intakeStatorCurrentAmps) < 15))
                .andThen(doState(IntakeState.STILL));
    }

    /** Runs the rollers at the given state's voltage while scheduled, then stops them. */
    public Command runRollers(IntakeState state) {
        return Commands.startEnd(() -> setState(state), this::stop, this);
    }

    public void stop() {
        setState(IntakeState.STILL);
    }

    private void setState(IntakeState state) {
        currentState = state;
        io.setIntakeVoltage(state.volts);
    }

    public IntakeState getState() {
        return currentState;
    }

    public Command doState(IntakeState state) {
        return Commands.runOnce(
                () -> {
                    setState(state);
                },
                this);
    }

    public void setBrakeMode(boolean isBrakeMode) {
        io.setBrakeMode(isBrakeMode);
    }

    public static Intake createReal() {
        return new Intake(new IntakeIOTalonFX());
    }

    public static Intake createDummy() {
        return new Intake(new IntakeIO() {});
    }

    public static Intake createSim() {
        return new Intake(new IntakeIO() {});
    }
}
