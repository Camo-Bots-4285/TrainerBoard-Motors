
package frc.lib.util;

import frc.robot.Constants;
import java.util.HashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;

import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

/**
 * A tunable boolean value that can be adjusted from the dashboard during tuning.
 */
public class LoggedTunableBoolean implements BooleanSupplier, AutoCloseable {

    private static final String tableKey = "Tuning";

    private final String key;
    private boolean hasDefault = false;
    private boolean defaultValue;
    private TunableBoolean dashboardBoolean;
    private final Map<Integer, Boolean> lastHasChangedValues = new HashMap<>();

    public LoggedTunableBoolean(String dashboardKey) {
        this.key = tableKey + "/" + dashboardKey;
    }

    public LoggedTunableBoolean(String dashboardKey, boolean defaultValue) {
        this(dashboardKey);
        initDefault(defaultValue);
    }

    public void initDefault(boolean defaultValue) {
        if (!hasDefault) {
            hasDefault = true;
            this.defaultValue = defaultValue;

            if (Constants.TUNING_MODE) {
                dashboardBoolean = Tunables.addBoolean(key, defaultValue);
            }
        }
    }

    public boolean get() {
        if (!hasDefault) return false;
        return Constants.TUNING_MODE ? dashboardBoolean.get() : defaultValue;
    }

    public boolean hasChanged(int id) {
        boolean currentValue = get();
        Boolean lastValue = lastHasChangedValues.get(id);

        if (lastValue == null || currentValue != lastValue) {
            lastHasChangedValues.put(id, currentValue);
            return true;
        }

        return false;
    }

    public static void ifChanged(int id, Consumer<boolean[]> action,
            LoggedTunableBoolean... tunableBooleans) {

        boolean changed = false;

        for (LoggedTunableBoolean tunable : tunableBooleans) {
            if (tunable.hasChanged(id)) changed = true;
        }

        if (changed) {
            boolean[] values = new boolean[tunableBooleans.length];

            for (int i = 0; i < tunableBooleans.length; i++) {
                values[i] = tunableBooleans[i].get();
            }

            action.accept(values);
        }
    }

    public static void ifChanged(int id, Runnable action,
            LoggedTunableBoolean... tunableBooleans) {
        ifChanged(id, values -> action.run(), tunableBooleans);
    }

    @Override
    public boolean getAsBoolean() {
        return get();
    }

    @Override
    public void close() {
        if (dashboardBoolean != null) {
            dashboardBoolean.close();
            dashboardBoolean = null;
        }
    }
}
