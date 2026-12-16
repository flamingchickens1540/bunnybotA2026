package org.team1540.robot.subsystems.LEDs;

import static org.team1540.robot.subsystems.LEDs.LEDsConstants.*;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

// Going for a black, red, orange theme --- like fire --- that cycles through the three colors

public class LEDs extends SubsystemBase {
    private final AddressableLED LEDStrip = new AddressableLED(intakeLightsID);
    private final AddressableLEDBuffer LEDBuffer = new AddressableLEDBuffer(totalNumLEDs);

    private int counter = 0;
    private int offset = 0;

    public LEDs() {
        LEDStrip.setLength(LEDBuffer.getLength());
        LEDStrip.setData(LEDBuffer);
        LEDStrip.start();
    }

    @Override
    public void periodic() {
        // LEDs should cycle every 140 milliseconds
        if (counter % 7 == 0) offset++;

        for (int i = 0; i < LEDBuffer.getLength(); i++) {
            // Keeping 4 LEDs of each of the 3 colors in a block to make the colors more visible
            int phase = ((i + offset) / 4) % 3;
            if (phase == 0) LEDBuffer.setLED(i, Color.kBlack);
            else if (phase == 1) LEDBuffer.setLED(i, Color.kDarkRed);
            else LEDBuffer.setLED(i, Color.kDarkOrange);
        }

        counter++;
        // Send updated color data to LED strip
        LEDStrip.setData(LEDBuffer);
    }
}
