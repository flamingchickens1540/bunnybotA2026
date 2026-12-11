package org.team1540.robot.subsystems.Leds;

import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.util.Color;

import static edu.wpi.first.units.Units.*;

public class CustomLedPatterns {
    static Distance ledSpacing = Meters.of(1/120);
    /// change based off spacing

    public static LEDPattern base = LEDPattern.gradient(
            LEDPattern.GradientType.kDiscontinuous,
            Color.fromHSV(47,80,76),
            Color.fromHSV(224,80,76));

    public static LEDPattern wallEDefaultPattern = base.scrollAtRelativeSpeed(Percent.per(Second).of(25));

}
