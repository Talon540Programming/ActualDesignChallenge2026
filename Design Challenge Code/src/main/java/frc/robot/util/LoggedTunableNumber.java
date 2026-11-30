// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.util;

import frc.robot.Constants;
import java.util.HashMap;
import java.util.Map;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * A number editable from NetworkTables while {@link Constants#TUNING_MODE} is true, and frozen at
 * its default when it is false. Pattern from Team 6328.
 */
public class LoggedTunableNumber implements DoubleSupplier {
  private static final String TABLE_KEY = "/SmartDashboard/Tuning";

  private final String key;
  private boolean hasDefault = false;
  private double defaultValue;
  private LoggedNetworkNumber networkNumber;
  private final Map<Integer, Double> lastHasChangedValues = new HashMap<>();

  public LoggedTunableNumber(String dashboardKey) {
    this.key = TABLE_KEY + "/" + dashboardKey;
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
        networkNumber = new LoggedNetworkNumber(key, defaultValue);
      }
    }
  }

  public double get() {
    if (!hasDefault) {
      return 0.0;
    }
    return Constants.TUNING_MODE ? networkNumber.get() : defaultValue;
  }

  /** True if the value changed since the last call with this same id. True on the first call. */
  public boolean hasChanged(int id) {
    double currentValue = get();
    Double lastValue = lastHasChangedValues.get(id);
    if (lastValue == null || currentValue != lastValue) {
      lastHasChangedValues.put(id, currentValue);
      return true;
    }
    return false;
  }

  /** Runs {@code action} with all current values if any of {@code numbers} changed. */
  public static void ifChanged(int id, Consumer<double[]> action, LoggedTunableNumber... numbers) {
    boolean changed = false;
    for (LoggedTunableNumber number : numbers) {
      // Deliberately not short-circuiting: every number must record its value this pass.
      changed |= number.hasChanged(id);
    }
    if (changed) {
      double[] values = new double[numbers.length];
      for (int i = 0; i < numbers.length; i++) {
        values[i] = numbers[i].get();
      }
      action.accept(values);
    }
  }

  @Override
  public double getAsDouble() {
    return get();
  }
}
