package org.team1540.robot.subsystems.Intake;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.team1540.robot.util.LoggedTracer;

public class Intake extends SubsystemBase {
    private static boolean hasInstance = false;
    private final IntakeIO io;
    private final Alert alertIntakeDisconnected = new Alert("Intake disconnected", Alert.AlertType.kError);

    private Intake(IntakeIO intakeIO) {
        if (hasInstance) throw new IllegalStateException("There is already an intake instance");
        hasInstance = true;
        io = intakeIO;
    }

    @Override
    public void periodic() {
        LoggedTracer.reset();
        LoggedTracer.record("Intake");
    }

    public void intake() {
        io.setIntakeVoltage(IntakeConstants.intakeVolts);
    }

    public void outtake() {
        io.setIntakeVoltage(IntakeConstants.outtakeVolts);
    }

    public Command intakeCommand() {
        return Commands.startEnd(this::intake, this::stop, this);
    }

    public Command outtakeCommand() {
        return Commands.startEnd(this::outtake, this::stop, this);
    }

    public void stop() {
        io.setIntakeVoltage(0);
    }

    public void setBrakeMode(boolean isBrakeMode) {
        io.setBrakeMode(isBrakeMode);
    }

    public boolean hasCone() {
        return false;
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
