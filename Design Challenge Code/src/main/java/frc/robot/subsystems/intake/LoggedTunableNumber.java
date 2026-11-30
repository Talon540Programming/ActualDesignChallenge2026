package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * A number that can be changed live from Elastic while TUNING_MODE is true.
 *
 * <p>When TUNING_MODE is false, nothing is published and get() always returns the default value.
 */
public class LoggedTunableNumber {
  private final double defaultValue;
  private final LoggedNetworkNumber dashboardNumber; // null when not in tuning mode
  private double lastValue;

  /**
   * @param name name shown in NetworkTables under the Intake/Tuning table, e.g. "ForwardVolts"
   * @param defaultValue value to use until someone changes it (from IntakeConstants)
   */
  public LoggedTunableNumber(String name, double defaultValue) {
    this.defaultValue = defaultValue;
    this.lastValue = defaultValue;

    if (IntakeConstants.TUNING_MODE) {
      dashboardNumber = new LoggedNetworkNumber(IntakeConstants.TUNING_TABLE + name, defaultValue);
    } else {
      dashboardNumber = null;
    }
  }

  /** Returns the current value (the default when tuning mode is off). */
  public double get() {
    return dashboardNumber != null ? dashboardNumber.get() : defaultValue;
  }

  /** Returns true if the value changed since the last time hasChanged() was called. */
  public boolean hasChanged() {
    double current = get();
    if (current != lastValue) {
      lastValue = current;
      return true;
    }
    return false;
  }
}
