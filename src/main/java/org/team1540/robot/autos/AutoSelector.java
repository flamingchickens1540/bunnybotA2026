package org.team1540.robot.autos;

import org.team1540.robot.RobotState; //Figure out if this is the correct class
import org.team1540.robot.autos.AutoConfigurator.StartingLocation;

import java.util.HashMap;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;

import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class AutoSelector {
    private static final AutoRoutineData defaultAuto = new AutoRoutineData(
        "None",
        StartingLocation.CENTER,
        Optional.empty(),
        List.of(),
        Commands.none() // Replace with your default command
    );

    private final LoggedDashboardChooser<AutoRoutineData> autoChooser = new LoggedDashboardChooser<>("Auto/Auto Selector");
    private final HashMap<String, Supplier<AutoRoutineData>> autoRoutines = new HashMap<>();

    private AutoRoutineData selectedAuto;
    private AutoRoutineData configuredAuto; //not used?

    public AutoSelector(AutoConfigurator autoConfigurator) {
        autoChooser.addDefaultOption(defaultAuto.name(), defaultAuto);
        selectedAuto = defaultAuto;
        autoChooser.onChange(autoName -> {
            selectedAuto =
                    autoRoutines.getOrDefault(autoName, () -> defaultAuto).get();
            RobotState.getInstance().setSelectedAuto(selectedAuto);
        });

        addAuto("Configured Auto", autoConfigurator::getSelectedAuto);
        autoConfigurator.addChangeListener(auto -> {
            configuredAuto = autoConfigurator.getSelectedAuto();
            if (chooser.get() != null && chooser.get().equals("Configured Auto")) {
                selectedAuto = configuredAuto;
                RobotState.getInstance().setSelectedAuto(selectedAuto);
            }
        });
    }

    public void addAuto(String name, Supplier<AutoRoutineData> auto) {
        autoChooser.addOption(name, auto.get());
        autoRoutines.put(name, auto);
    }

    public AutoRoutineData getSelectedAuto() {
        return selectedAuto;
    }

    public void addCmd(String name, Supplier<Command> cmd){
        addAuto(name, () -> new AutoRoutineData(
            name,
            StartingLocation.CENTER,
            Optional.empty(), 
            List.of(),
            cmd.get()
        ));
    }
}
