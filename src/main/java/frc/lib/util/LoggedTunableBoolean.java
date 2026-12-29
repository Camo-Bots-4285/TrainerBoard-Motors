
package frc.lib.util;

import frc.robot.Constants;
<<<<<<< Updated upstream

import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import java.util.Arrays;
=======
>>>>>>> Stashed changes
import java.util.HashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
<<<<<<< Updated upstream

/**
 * A tunable boolean value that can be adjusted from the dashboard during tuning.
 *
 * <p>When {@link frc.robot.Constants#tuningMode} is enabled, this class reads values from
 * NetworkTables, allowing real-time tuning without redeploying code. When tuning mode is disabled,
 * it returns the default value.
 *
 * <p>Example usage:
 *
 * <pre>{@code
 * private static final LoggedTunableBoolean enableAutoAlign =
 *     new LoggedTunableBoolean("Drive/EnableAutoAlign", true);
 *
 * if (enableAutoAlign.get()) {
 *     // Auto-align is enabled
 * }
 * }</pre>
=======

import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

/**
 * A tunable boolean value that can be adjusted from the dashboard during tuning.
>>>>>>> Stashed changes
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
<<<<<<< Updated upstream
            if (Constants.tuningMode) {
                dashboardBoolean = new LoggedNetworkBoolean(key, defaultValue);
=======

            if (Constants.TUNING_MODE) {
                dashboardBoolean = Tunables.addBoolean(key, defaultValue);
>>>>>>> Stashed changes
            }
        }
    }

    public boolean get() {
<<<<<<< Updated upstream
        if (!hasDefault) {
            return false;
        } else {
            return Constants.tuningMode ? dashboardBoolean.get() : defaultValue;
        }
=======
        if (!hasDefault) return false;
        return Constants.TUNING_MODE ? dashboardBoolean.get() : defaultValue;
>>>>>>> Stashed changes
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

<<<<<<< Updated upstream
    /**
     * Runs action if any of the tunableBooleans have changed
     *
     * @param id Unique identifier for the caller to avoid conflicts when shared between multiple *
     *     objects. Recommended approach is to pass the result of "hashCode()"
     * @param action Callback to run when any of the tunable booleans have changed. Access tunable
     *     booleans in order inputted in method
     * @param tunableBooleans All tunable booleans to check
     */
    public static void ifChanged(
            int id, Consumer<boolean[]> action, LoggedTunableBoolean... tunableBooleans) {
        if (Arrays.stream(tunableBooleans)
                .anyMatch(tunableBoolean -> tunableBoolean.hasChanged(id))) {
            Boolean[] array =
                    Arrays.stream(tunableBooleans)
                            .map(LoggedTunableBoolean::get)
                            .toArray(Boolean[]::new);
            boolean[] array2 = new boolean[array.length];
            for (int i = 0; i < array.length; i++) {
                array2[i] = array[i].booleanValue();
=======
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
>>>>>>> Stashed changes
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
