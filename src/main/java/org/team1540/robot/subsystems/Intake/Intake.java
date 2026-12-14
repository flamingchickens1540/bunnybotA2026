package org.team1540.robot.subsystems.Intake;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.util.LoggedTracer;

/**
 * Roller intake on the wrist, run open-loop at fixed voltages from {@link IntakeConstants}. Picking
 * up a tipped cone uses the opposite roller direction from an upright cone. There is no game-piece
 * sensor. Only one instance may exist.
 */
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

    /** Reads and logs sensors and updates the disconnect alert. */
    @Override
    public void periodic() {
        LoggedTracer.reset();
        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);

        alertIntakeDisconnected.set(!inputs.intakeConnected);

        LoggedTracer.record("Intake");
    }

    /** Runs the rollers to pull in an upright cone. */
    public void intake() {
        io.setIntakeVoltage(IntakeConstants.intakeVolts);
    }

    /** Runs the rollers to push out an upright cone. */
    public void outtake() {
        io.setIntakeVoltage(IntakeConstants.outtakeVolts);
    }

    /** Runs the rollers to pull in a tipped cone (opposite direction from upright). */
    public void intakeTipped() {
        io.setIntakeVoltage(IntakeConstants.tippedIntakeVolts);
    }

    /** Runs the rollers to push out a tipped cone (opposite direction from upright). */
    public void outtakeTipped() {
        io.setIntakeVoltage(IntakeConstants.tippedOuttakeVolts);
    }

    /** Applies a small inward voltage so an upright cone does not slip out. */
    public void holdCone() {
        io.setIntakeVoltage(IntakeConstants.holdVolts);
    }

    /** Applies a small inward voltage so a tipped cone does not slip out. */
    public void holdConeTipped() {
        io.setIntakeVoltage(IntakeConstants.tippedHoldVolts);
    }

    /** Pushes out an upright cone while scheduled, then stops the rollers. */
    public Command outtakeCommand() {
        return Commands.startEnd(this::outtake, this::stop, this);
    }

    /** Pushes out a tipped cone while scheduled, then stops the rollers. */
    public Command outtakeTippedCommand() {
        return Commands.startEnd(this::outtakeTipped, this::stop, this);
    }

    /**
     * Pulls in an upright cone while scheduled. When it ends the hold voltage stays on until another
     * intake command runs.
     */
    public Command intakeHoldCommand() {
        return Commands.startEnd(this::intake, this::holdCone, this);
    }

    /**
     * Pulls in a tipped cone while scheduled. When it ends the tipped hold voltage stays on until
     * another intake command runs.
     */
    public Command intakeTippedHoldCommand() {
        return Commands.startEnd(this::intakeTipped, this::holdConeTipped, this);
    }

    /** Sets the rollers to 0 V. */
    public void stop() {
        io.setIntakeVoltage(0);
    }

    /** @param isBrakeMode true for brake, false for coast */
    public void setBrakeMode(boolean isBrakeMode) {
        io.setBrakeMode(isBrakeMode);
    }

    /** @return whether a cone is held. Not implemented: there is no sensor, so always false. */
    public boolean hasCone() {
        return false;
    }

    /** @return an intake using the real TalonFX */
    public static Intake createReal() {
        return new Intake(new IntakeIOTalonFX());
    }

    /** @return an intake with no hardware, for running without one */
    public static Intake createDummy() {
        return new Intake(new IntakeIO() {});
    }

    /** @return an intake for simulation. No physics yet, so it behaves like the dummy. */
    public static Intake createSim() {
        return new Intake(new IntakeIO() {});
    }
}
