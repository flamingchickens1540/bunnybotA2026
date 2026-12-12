package org.team1540.robot.subsystems.Intake;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.util.LoggedTracer;

/** Single-motor roller intake run at fixed voltages. */
public class Intake extends SubsystemBase {
    private static boolean hasInstance = false;
    private final IntakeIO io;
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

    /** Runs the rollers inward. */
    public void intake() {
        io.setIntakeVoltage(IntakeConstants.intakeVolts);
    }

    /** Runs the rollers outward. */
    public void outtake() {
        io.setIntakeVoltage(IntakeConstants.outtakeVolts);
    }

    /** Intakes while scheduled, then stops. */
    public Command intakeCommand() {
        return Commands.startEnd(this::intake, this::stop, this);
    }

    /** Outtakes while scheduled, then stops. */
    public Command outtakeCommand() {
        return Commands.startEnd(this::outtake, this::holdConeInverse, this);
    }

    public Command holdConeInverse() {
        return Commands.run(
                () -> {

                    io.setIntakeVoltage(6);
                },
                this);
    }

    /** Stops the rollers. */
    public void stop() {
        io.setIntakeVoltage(0);
    }

    /** @param isBrakeMode true for brake, false for coast */
    public void setBrakeMode(boolean isBrakeMode) {
        io.setBrakeMode(isBrakeMode);
    }

    /** @return whether a cone is held (not implemented, always false) */
    public boolean hasCone() {
        return false;
    }

    /** @return an intake backed by real TalonFX hardware */
    public static Intake createReal() {
        return new Intake(new IntakeIOTalonFX());
    }

    /** @return an intake with no-op IO */
    public static Intake createDummy() {
        return new Intake(new IntakeIO() {});
    }

    /** @return an intake for simulation (currently no-op IO) */
    public static Intake createSim() {
        return new Intake(new IntakeIO() {});
    }
}
