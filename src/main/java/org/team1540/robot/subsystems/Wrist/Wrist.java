package org.team1540.robot.subsystems.Wrist;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.util.LoggedTracer;
import org.team1540.robot.util.LoggedTunableNumber;

public class Wrist extends SubsystemBase {
    private static boolean hasInstance = false;

    private final WristIO io;
    private final WristIOInputsAutoLogged inputs = new WristIOInputsAutoLogged();
    private Rotation2d setpoint = new Rotation2d(0);

    private final Alert wristDisconnectedAlert = new Alert("Wrist disconnected", Alert.AlertType.kError);

    private final LoggedTunableNumber kP = new LoggedTunableNumber("Wrist/kP", WristConstants.WRIST_KP);
    private final LoggedTunableNumber kI = new LoggedTunableNumber("Wrist/kI", WristConstants.WRIST_KI);
    private final LoggedTunableNumber kD = new LoggedTunableNumber("Wrist/kD", WristConstants.WRIST_KD);
    private final LoggedTunableNumber kG = new LoggedTunableNumber("Wrist/kG", WristConstants.WRIST_KG);
    private final LoggedTunableNumber kS = new LoggedTunableNumber("Wrist/kS", WristConstants.WRIST_KS);
    private final LoggedTunableNumber kV = new LoggedTunableNumber("Wrist/kV", WristConstants.WRIST_KV);

    private TrapezoidProfile trapezoidProfile = new TrapezoidProfile(new TrapezoidProfile.Constraints(
            WristConstants.WRIST_CRUISE_VELOCITY_RPS, WristConstants.WRIST_ACCELERATION_RPS2));

    private Wrist(WristIO wristIO) {
        if (hasInstance) throw new IllegalStateException("Instance already exists");
        hasInstance = true;
        io = wristIO;
    }

    @Override
    public void periodic() {
        LoggedTracer.reset();
        io.updateInputs(inputs);
        Logger.processInputs("Wrist", inputs);

        LoggedTunableNumber.ifChanged(hashCode(), () -> io.setWristFF(kS.get(), kV.get(), kG.get()), kS, kV, kG);
        LoggedTunableNumber.ifChanged(hashCode(), () -> io.setWristPID(kP.get(), kI.get(), kD.get()), kP, kI, kD);

        wristDisconnectedAlert.set(!inputs.wristConnected);

        LoggedTracer.record("Wrist");
    }

    public void holdPosition() {
        moveToSetpoint();
    }

    public void moveToSetpoint() {
        io.moveToPosition(setpoint);
    }

    public Rotation2d getPosition() {
        return inputs.wristPosition;
    }

    public void setBrakeMode(boolean isBrakeMode) {
        io.setBrakeMode(isBrakeMode);
    }

    @AutoLogOutput(key = "Wrist/AtSetpoint")
    public boolean isAtSetpoint() {
        return MathUtil.isNear(
                setpoint.getRotations(),
                getPosition().getRotations(),
                WristConstants.WRIST_ERROR_TOLERANCE.getRotations());
    }

    @AutoLogOutput(key = "Wrist/Setpoint")
    public Rotation2d getSetpoint() {
        return setpoint;
    }

    @AutoLogOutput(key = "Wrist/TimeToSetpoint")
    public double timeToSetpoint() {
        return isAtSetpoint() ? 0 : timeToSetpoint(getSetpoint());
    }

    public double timeToSetpoint(Rotation2d setpoint) {
        trapezoidProfile.calculate(
                0,
                new TrapezoidProfile.State(getPosition().getRotations(), inputs.wristMotorVelocityRPS),
                new TrapezoidProfile.State(setpoint.getRotations(), 0));
        return trapezoidProfile.totalTime();
    }

    public Command commandMoveToPosition(Rotation2d position) {
        return Commands.run(
                        () -> {
                            setpoint = Rotation2d.fromRotations(MathUtil.clamp(
                                    position.getRotations(),
                                    WristConstants.WRIST_MIN_ANGLE.getRotations(),
                                    WristConstants.WRIST_MAX_ANGLE.getRotations()));
                            moveToSetpoint();
                        },
                        this)
                .until(this::isAtSetpoint);
    }

    public Command commandMoveRelative(Rotation2d amount) {
        return Commands.runOnce(
                        () -> setpoint = Rotation2d.fromRotations(MathUtil.clamp(
                                amount.getRotations() + setpoint.getRotations(),
                                WristConstants.WRIST_MIN_ANGLE.getRotations(),
                                WristConstants.WRIST_MAX_ANGLE.getRotations())),
                        this)
                .andThen(Commands.run(this::moveToSetpoint, this))
                .until(this::isAtSetpoint);
    }

    public Command zeroMotorPosition(Rotation2d position) {
        return Commands.runOnce(() -> io.zeroToPosition(position));
    }

    public Command performZeroingSequence() {
        return Commands.runOnce(
                        () -> {
                            // Soft limits would stop the arm before the hard stop if the encoder is off
                            io.setSoftwareLimits(false);
                            io.setWristVoltage(-3); // TalonFX keeps applying this until told otherwise
                        },
                        this)
                // Skip the startup current spike, then wait for the stall against the hard stop
                .andThen(Commands.waitSeconds(0.3))
                .andThen(Commands.waitUntil(() -> Math.abs(inputs.wristStatorCurrentAmps) > 40))
                // .andThen(zeroMotorPosition(Rotation2d.kZero))
                .andThen(zeroMotorPosition(Rotation2d.fromDegrees(WristConstants.ZERO_TO_CALCULATED_ZERO.getDegrees())))
                .andThen(Commands.runOnce(() -> setpoint = Rotation2d.kZero))
                // Runs even if the command is interrupted, so the arm never stays pushing at -3 V
                .finallyDo(() -> {
                    io.setWristVoltage(0);
                    io.setSoftwareLimits(true);
                });
    }

    public static Wrist createReal() {
        return new Wrist(new WristIOTalonFX());
    }

    public static Wrist createDummy() {
        return new Wrist(new WristIOTalonFX() {});
    }

    //    public static Wrist createSim() {
    //        return new Arm(new ArmIO() {});
    //    }
}
