
package org.team1540.robot.subsystems.wrist;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import org.littletonrobotics.junction.Logger;

public class Wrist extends SubsystemBase {

    private final WristIO io;

    private final WristInputsAutoLogged inputs =
            new WristInputsAutoLogged();

    private final ProfiledPIDController controller =
            new ProfiledPIDController(
                    WristConstants.kP,
                    WristConstants.kI,
                    WristConstants.kD,
                    new TrapezoidProfile.Constraints(
                            WristConstants.MAX_VELOCITY_RAD_PER_SEC,
                            WristConstants.MAX_ACCELERATION_RAD_PER_SEC_SQUARED
                    )
            );

    private boolean controlEnabled = false;

    public Wrist(WristIO io) {

        this.io = io;

        controller.setTolerance(
                WristConstants.POSITION_TOLERANCE_RAD,
                WristConstants.VELOCITY_TOLERANCE_RAD_PER_SEC
        );
    }

    // Set a target wrist angle, setpoint
    public void setGoal(Rotation2d goal) {

        double limitedGoal = MathUtil.clamp(
                goal.getRadians(),
                WristConstants.MIN_ANGLE_RAD,
                WristConstants.MAX_ANGLE_RAD
        );

        // fixed here!! yayyy
        controller.reset(
                inputs.wristPosition.getRadians(),
                inputs.wristVelocityRadPerSec
        );

        controller.setGoal(limitedGoal);

        controlEnabled = true;
    }

    // Disable closed-loop control and stop the motor
    public void stop() {

        controlEnabled = false;
        io.setVoltage(0.0);
    }

    // Command factory for moving to a target angle
    public Command goToAngleCommand(Rotation2d goal) {

        return runOnce(() -> setGoal(goal))
                .andThen(Commands.waitUntil(controller::atGoal))
                .finallyDo(interrupted -> stop());
    }

    // Check whether the wrist reached its target
    public boolean atGoal() {
        return controller.atGoal();
    }

    @Override
    public void periodic() {

        io.updateInputs(inputs);

        Logger.processInputs("Wrist", inputs);

        if (controlEnabled) {

            double outputVolts =
                    controller.calculate(inputs.wristPosition.getRadians());

            io.setVoltage(outputVolts);

            Logger.recordOutput(
                    "Wrist/SetpointPositionRad",
                    controller.getSetpoint().position
            );

            Logger.recordOutput(
                    "Wrist/SetpointVelocityRadPerSec",
                    controller.getSetpoint().velocity
            );

            Logger.recordOutput(
                    "Wrist/PIDOutputVolts",
                    outputVolts
            );
        }
    }
}
