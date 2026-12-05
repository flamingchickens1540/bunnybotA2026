package org.team1540.robot.subsystems.Intake;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.team1540.robot.util.LoggedTracer;

public class Intake extends SubsystemBase {
    private static boolean hasInstance = false;
    private final IntakeIO io;
    // private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
    private final Alert alertIntakeDisconnected = new Alert("Intake disconnected", Alert.AlertType.kError);

    private Intake(IntakeIO intakeIO) {
        if (hasInstance) throw new IllegalStateException("There is already an intake instance");
        hasInstance = true;
        io = intakeIO;
    }

    @Override
    public void periodic() {
        LoggedTracer.reset();
        // io.updateInputs(inputs);
        // Logger.processInputs("Intake", inputs);
        // need to disable motor disconnect alerts in dummy & simulation modes
        // alertIntakeDisconnected.set(!inputs.intakeConnected);
        LoggedTracer.record("Intake");
    }

    // run intake rollers inwards
    public void intake() {
        io.setIntakeVoltage(IntakeConstants.intakeVolts);
    }

    // run intake rollers outwards
    public void outtake() {
        io.setIntakeVoltage(IntakeConstants.outtakeVolts);
    }

    // hold command to collect a game piece
    public Command intakeCommand() {
        return Commands.startEnd(this::intake, this::stop, this);
    }

    // hold command to eject a game piece
    public Command outtakeCommand() {
        return Commands.startEnd(this::outtake, this::stop, this);
    }

    // stop intake rollers
    public void stop() {
        io.setIntakeVoltage(0);
    }

    // change motor neutral mode
    public void setBrakeMode(boolean isBrakeMode) {
        io.setBrakeMode(isBrakeMode);
    }

    public boolean hasCone() {
        return false;
    }

    // factory methods
    // create subsystem w hardware
    public static Intake createReal() {
        return new Intake(new IntakeIOTalonFX());
    }
    // create subsystem w/o hardware
    public static Intake createDummy() {
        return new Intake(new IntakeIO() {});
    }
    // placeholder for simulation
    public static Intake createSim() {
        return new Intake(new IntakeIO() {});
    }
}
