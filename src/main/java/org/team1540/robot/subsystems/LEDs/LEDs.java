package org.team1540.robot.subsystems.LEDs;

import static edu.wpi.first.units.Units.Seconds;
import static org.team1540.robot.subsystems.LEDs.LEDsConstants.*;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.EnumMap;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

// Going for a black, red, orange theme --- like fire --- that cycles through the three colors

public class LEDs extends SubsystemBase {

    /** LED states, highest priority first. The first active state is shown. */
    public enum LEDState {
        ZEROING(LEDPattern.solid(Color.kYellow).blink(Seconds.of(0.1))),
        ALIGNING(LEDPattern.solid(Color.kBlue).blink(Seconds.of(0.15))),
        OUTTAKING(LEDPattern.solid(Color.kPurple).blink(Seconds.of(0.1))),
        INTAKING(LEDPattern.solid(Color.kDarkOrange).blink(Seconds.of(0.15))),
        HOLDING(LEDPattern.solid(Color.kGreen)),
        ENABLED(LEDPattern.solid(Color.kDarkRed)),
        DISABLED(null); // fire animation

        public final LEDPattern pattern;

        LEDState(LEDPattern pattern) {
            this.pattern = pattern;
        }
    }

    private final AddressableLED LEDStrip = new AddressableLED(intakeLightsID);
    private final AddressableLEDBuffer LEDBuffer = new AddressableLEDBuffer(totalNumLEDs);

    // States turned on by commands (count, so overlapping commands work)
    private final EnumMap<LEDState, Integer> requested = new EnumMap<>(LEDState.class);
    // States read from the robot every loop
    private final EnumMap<LEDState, BooleanSupplier> conditions = new EnumMap<>(LEDState.class);

    private int counter = 0;
    private int offset = 0;

    public LEDs() {
        LEDStrip.setLength(LEDBuffer.getLength());
        LEDStrip.setData(LEDBuffer);
        LEDStrip.start();
    }

    /** Shows a state whenever the condition is true. */
    public void setCondition(LEDState state, BooleanSupplier condition) {
        conditions.put(state, condition);
    }

    /** Shows a state while this command runs. Does not require the LEDs, so it never interrupts anything. */
    public Command indicate(LEDState state) {
        return Commands.startEnd(
                        () -> requested.merge(state, 1, Integer::sum), () -> requested.merge(state, -1, Integer::sum))
                .ignoringDisable(true);
    }

    /** Shows a state while the given command runs. */
    public Command whileRunning(Command command, LEDState state) {
        return command.deadlineFor(indicate(state));
    }

    private boolean isActive(LEDState state) {
        if (requested.getOrDefault(state, 0) > 0) return true;
        BooleanSupplier condition = conditions.get(state);
        return condition != null && condition.getAsBoolean();
    }

    private LEDState currentState() {
        if (DriverStation.isDisabled()) return LEDState.DISABLED;
        for (LEDState state : LEDState.values()) {
            if (state == LEDState.ENABLED || state == LEDState.DISABLED) break;
            if (isActive(state)) return state;
        }
        return LEDState.ENABLED;
    }

    @Override
    public void periodic() {
        LEDState state = currentState();
        Logger.recordOutput("LEDs/State", state);

        if (state == LEDState.DISABLED) {
            applyFire();
        } else {
            state.pattern.applyTo(LEDBuffer);
        }

        // Send updated color data to LED strip
        LEDStrip.setData(LEDBuffer);
    }

    private void applyFire() {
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
    }
}
