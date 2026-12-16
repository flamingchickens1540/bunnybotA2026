package org.team1540.robot.MechanisimVisulizer;

public class MechanismVisualizerConstants {
    // elevator stuff
    public static double elevatorGearRatio = 3.0;
    public static double drumRadiusMeters = 47.75 / 2000; // drum radius (m) 47.75/2mm
    public static double elevatorVelocityStandardDeviation = 0.0;
    public static double elevatorPositionStandardDeviation = 0.0;

    public static double drivetrainSpeedMPS = 12;
    public static double drivetrainspeedMPT = drivetrainSpeedMPS / 100.0;

    // the height in meters when the carriage hits the top of the stage and it begins moving
    public static double secondStageHandOffMeters = 0.508;

    // arm stuff
    public static double armGearRatio = 11.0 / 72.0 * 16.0 / 72.0 * 15.0 / 36.0;
    public static double armRadiusMeters = 0.2474; // 10 in
    public static double armPositionStandardDeviation = 0.0;
    public static double armVelocityStandardDeviation = 0.0;
    public static double armMOIWorstMetersKG = 0.0006451625806 * 0.454 * 1827.285; // converting from in^2 lb to m^2 kg
    public static double armMOIBestMetersKG = 0.0006451625806 * 0.454 * 732.601; // converting from in^2 lb to m^2 kg

    public static double armMOIWithCone = 1; // max: 1827.285, min: 1187.633
    public static double armMOIWithoutCone = 1; // max: 1089.488, min: 732.601

    // wrist stuff
    public static double wristGearRatio = 1;
    public static double wristRadiusMeters = 1;
    public static double wristMOIWithCone = 0.0006451625806 * 0.454 * 419.810633; // in^2 lb 419.810633
    public static double wristMOIWithoutCone = 0.0006451625806 * 0.454 * 275.757; // in^2 lb 275.757
    public static double wristVelocityStandardDeviation = 0;
    public static double wristPositionStandardDeviation = 0.0;
}
