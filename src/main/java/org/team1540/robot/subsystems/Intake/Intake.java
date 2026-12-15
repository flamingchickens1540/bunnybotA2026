package org.team1540.robot.subsystems.Intake;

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

    //    public void intake() {
    //        io.setIntakeVoltage(IntakeConstants.intakeVolts);
    //    }
    //
    //    public void outtake() {
    //        io.setIntakeVoltage(IntakeConstants.outtakeVolts);
    //    }
    //
    //    public void intakeTipped() {
    //        io.setIntakeVoltage(IntakeConstants.tippedIntakeVolts);
    //    }
    //
    //    public void outtakeTipped() {
    //        io.setIntakeVoltage(IntakeConstants.tippedOuttakeVolts);
    //    }
    //
    //    public void holdCone() {
    //        io.setIntakeVoltage(IntakeConstants.holdVolts);
    //    }
    //
    //    public void holdConeTipped() {
    //        io.setIntakeVoltage(IntakeConstants.tippedHoldVolts);
    //    }
    //
    //    public Command outtakeCommand() {
    //        return Commands.run(this::outtake, this).finallyDo(this::stop);
    //    }
    //
    //    public Command outtakeTippedCommand() {
    //        return Commands.run(this::outtakeTipped, this).finallyDo(this::stop);
    //    }
    //
    //    public Command intakeHoldCommand() {
    //        return Commands.startEnd(this::intake, this::holdCone, this);
    //    }
    //
    //    public Command intakeTippedHoldCommand() {
    //        return Commands.startEnd(this::intakeTipped, this::holdConeTipped, this);
    //    }

    public void stop() {
        io.setIntakeVoltage(0);
    }

    public Command doState(IntakeState state) {
        return Commands.run(
                () -> {
                    io.setIntakeVoltage(state.volts);
                },
                this);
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
