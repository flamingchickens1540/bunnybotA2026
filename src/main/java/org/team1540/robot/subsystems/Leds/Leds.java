package org.team1540.robot.subsystems.Leds;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static org.team1540.robot.subsystems.Leds.CustomLedPatterns.wallEDefaultPattern;
import static org.team1540.robot.subsystems.Leds.LedConstants.LED_LENGTH;
import static org.team1540.robot.subsystems.Leds.LedConstants.LED_PORT;

public class Leds extends SubsystemBase {
    public final AddressableLED ledStrip = new AddressableLED(LED_PORT);
    public final AddressableLEDBuffer ledStripBuffer = new AddressableLEDBuffer(LED_LENGTH);

    public Leds() {
        ledStrip.setLength(ledStripBuffer.getLength());
        ledStrip.start();
        wallEDefaultPattern.applyTo(ledStripBuffer);
        ledStrip.setData(ledStripBuffer);
    }

}
