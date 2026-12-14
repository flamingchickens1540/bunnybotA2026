package org.team1540.robot.subsystems.Drivetrain;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import org.team1540.robot.Constants;

public class ModuleIOSim implements ModuleIO {

    private final DCMotorSim driveSim;
    private final DCMotorSim turnSim;

    private final PIDController drivePID = new PIDController(0.1, 0, 0);

    private final PIDController turnPID = new PIDController(8.0, 0, 0.1);

    private final double driveKV;

    private boolean driveClosedLoop = false;
    private boolean turnClosedLoop = false;

    private double driveSetpoint = 0.0;
    private double turnSetpoint = 0.0;

    private double driveVolts = 0.0;
    private double turnVolts = 0.0;

    public ModuleIOSim(SwerveModuleConstants<?, ?, ?> constants) {

        DCMotor driveMotor = DCMotor.getKrakenX60(1);
        DCMotor turnMotor = DCMotor.getKrakenX60(1);

        driveSim = new DCMotorSim(
                LinearSystemId.createDCMotorSystem(driveMotor, 0.025, constants.DriveMotorGearRatio), driveMotor);

        turnSim = new DCMotorSim(
                LinearSystemId.createDCMotorSystem(turnMotor, 0.004, constants.SteerMotorGearRatio), turnMotor);

        driveKV = 12.0 * constants.DriveMotorGearRatio / driveMotor.freeSpeedRadPerSec;

        turnPID.enableContinuousInput(-Math.PI, Math.PI);
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {

        if (driveClosedLoop) {
            driveVolts =
                    drivePID.calculate(driveSim.getAngularVelocityRadPerSec(), driveSetpoint) + driveKV * driveSetpoint;
        }

        if (turnClosedLoop) {
            turnVolts = turnPID.calculate(MathUtil.angleModulus(turnSim.getAngularPositionRad()), turnSetpoint);
        }

        driveVolts = MathUtil.clamp(driveVolts, -12, 12);
        turnVolts = MathUtil.clamp(turnVolts, -12, 12);

        driveSim.setInputVoltage(driveVolts);
        turnSim.setInputVoltage(turnVolts);

        driveSim.update(Constants.LOOP_PERIOD_SECS);
        turnSim.update(Constants.LOOP_PERIOD_SECS);

        // Drive motor inputs
        inputs.driveConnected = true;
        inputs.drivePositionRads = driveSim.getAngularPositionRad();

        inputs.driveVelocityRadPerSec = driveSim.getAngularVelocityRadPerSec();

        inputs.driveAppliedVolts = driveVolts;
        inputs.driveSupplyCurrentAmps = Math.abs(driveSim.getCurrentDrawAmps());

        // Steering motor inputs
        inputs.turnConnected = true;
        inputs.turnEncoderConnected = true;

        inputs.turnPosition = Rotation2d.fromRadians(turnSim.getAngularPositionRad());

        inputs.turnAbsolutePosition = inputs.turnPosition;

        inputs.turnVelocityRadPerSec = turnSim.getAngularVelocityRadPerSec();

        inputs.turnAppliedVolts = turnVolts;
        inputs.turnSupplyCurrentAmps = Math.abs(turnSim.getCurrentDrawAmps());

        // Odometry samples
        inputs.odometryTimestamps = new double[] {Timer.getFPGATimestamp()};

        inputs.odometryDrivePositionsRads = new double[] {inputs.drivePositionRads};

        inputs.odometryTurnPositions = new Rotation2d[] {inputs.turnPosition};
    }

    @Override
    public void setDriveVelocity(double velocityRadPerSec) {
        driveClosedLoop = true;
        driveSetpoint = velocityRadPerSec;
    }

    @Override
    public void setTurnPosition(Rotation2d rotation) {
        turnClosedLoop = true;
        turnSetpoint = MathUtil.angleModulus(rotation.getRadians());
    }

    @Override
    public void setDriveOpenLoop(double output) {
        driveClosedLoop = false;
        driveVolts = output;
    }

    @Override
    public void setTurnOpenLoop(double output) {
        turnClosedLoop = false;
        turnVolts = output;
    }
}
