
package frc.lib.util;

import frc.robot.Constants;
import java.util.HashMap;
import java.util.Map;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;

import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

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

            if (Constants.TUNING_MODE) {
                dashboardNumber = Tunables.addDouble(key, defaultValue);
            }
        }
    }

    public double get() {
        if (!hasDefault) return 0.0;
        return Constants.TUNING_MODE ? dashboardNumber.get() : defaultValue;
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
