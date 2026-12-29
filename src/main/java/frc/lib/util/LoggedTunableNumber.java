
package frc.lib.util;

import frc.robot.Constants;
<<<<<<< Updated upstream

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import java.util.Arrays;
=======
>>>>>>> Stashed changes
import java.util.HashMap;
import java.util.Map;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
<<<<<<< Updated upstream
=======

import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
>>>>>>> Stashed changes

/**
 * A tunable number that can be adjusted from the dashboard during tuning.
 */
public class LoggedTunableNumber implements DoubleSupplier, AutoCloseable {

    private static final String tableKey = "Tuning";

    private final String key;
    private boolean hasDefault = false;
    private double defaultValue;
    private TunableDouble dashboardNumber;
    private final Map<Integer, Double> lastHasChangedValues = new HashMap<>();

    public LoggedTunableNumber(String dashboardKey) {
        this.key = tableKey + "/" + dashboardKey;
    }

    public LoggedTunableNumber(String dashboardKey, double defaultValue) {
        this(dashboardKey);
        initDefault(defaultValue);
    }

    public void initDefault(double defaultValue) {
        if (!hasDefault) {
            hasDefault = true;
            this.defaultValue = defaultValue;
<<<<<<< Updated upstream
            if (Constants.tuningMode) {
                dashboardNumber = new LoggedNetworkNumber(key, defaultValue);
=======

            if (Constants.TUNING_MODE) {
                dashboardNumber = Tunables.addDouble(key, defaultValue);
>>>>>>> Stashed changes
            }
        }
    }

    public double get() {
<<<<<<< Updated upstream
        if (!hasDefault) {
            return 0.0;
        } else {
            return Constants.tuningMode ? dashboardNumber.get() : defaultValue;
        }
=======
        if (!hasDefault) return 0.0;
        return Constants.TUNING_MODE ? dashboardNumber.get() : defaultValue;
>>>>>>> Stashed changes
    }

    public boolean hasChanged(int id) {
        double currentValue = get();
        Double lastValue = lastHasChangedValues.get(id);

        if (lastValue == null || currentValue != lastValue) {
            lastHasChangedValues.put(id, currentValue);
            return true;
        }

        return false;
    }

<<<<<<< Updated upstream
    /**
     * Runs action if any of the tunableNumbers have changed
     *
     * @param id Unique identifier for the caller to avoid conflicts when shared between multiple *
     *     objects. Recommended approach is to pass the result of "hashCode()"
     * @param action Callback to run when any of the tunable numbers have changed. Access tunable
     *     numbers in order inputted in method
     * @param tunableNumbers All tunable numbers to check
     */
    public static void ifChanged(
            int id, Consumer<double[]> action, LoggedTunableNumber... tunableNumbers) {
        if (Arrays.stream(tunableNumbers).anyMatch(tunableNumber -> tunableNumber.hasChanged(id))) {
            action.accept(
                    Arrays.stream(tunableNumbers).mapToDouble(LoggedTunableNumber::get).toArray());
=======
    public static void ifChanged(int id, Consumer<double[]> action,
            LoggedTunableNumber... tunableNumbers) {

        boolean changed = false;

        for (LoggedTunableNumber tunable : tunableNumbers) {
            if (tunable.hasChanged(id)) changed = true;
        }

        if (changed) {
            double[] values = new double[tunableNumbers.length];

            for (int i = 0; i < tunableNumbers.length; i++) {
                values[i] = tunableNumbers[i].get();
            }

            action.accept(values);
>>>>>>> Stashed changes
        }
    }

    public static void ifChanged(int id, Runnable action,
            LoggedTunableNumber... tunableNumbers) {
        ifChanged(id, values -> action.run(), tunableNumbers);
    }

    @Override
    public double getAsDouble() {
        return get();
    }

    @Override
    public void close() {
        if (dashboardNumber != null) {
            dashboardNumber.close();
            dashboardNumber = null;
        }
    }
}
