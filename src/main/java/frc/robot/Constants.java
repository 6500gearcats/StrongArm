package frc.robot;

/** Settings live here so students can find the values used by each lesson. */
public final class Constants {
  public static final double LOOP_PERIOD_SECONDS = 0.020;

  private Constants() {}

  public static final class Operator {
    public static final int CONTROLLER_PORT = 0;
    public static final double STICK_DEADBAND = 0.10;

    private Operator() {}
  }

  public static final class ArmControl {
    public static final double MANUAL_MAX_VOLTS = 2.0;
    public static final double MAX_OUTPUT_VOLTS = 4.0;
    public static final double SYSID_RAMP_VOLTS_PER_SECOND = 0.25;
    public static final double SYSID_STEP_VOLTS = 2.0;
    public static final double SYSID_TIMEOUT_SECONDS = 4.0;
    public static final double MAX_FEEDBACK_AGE_SECONDS = 0.10;

    private ArmControl() {}
  }

  /**
   * Sensor telemetry works before commissioning; verify EVERY motor setting before enabling output.
   *
   * <p>NaN deliberately means "unknown". The zero sensor offset and direction are starting values
   * for reading the CANcoder, not a calibrated arm angle. Simulation does not use these values.
   * Positive voltage and positive CANcoder rotation must both raise the arm; zero angle is horizontal.
   */
  public static final class ArmHardware {
    public static final boolean COMMISSIONED = false;
    public static final int MOTOR_CAN_ID = 12;
    public static final int CANCODER_CAN_ID = 13;
    public static final String CAN_BUS = "rio";
    public static final double MOTOR_ROTATIONS_PER_ARM_ROTATION = Double.NaN;
    public static final boolean MOTOR_CLOCKWISE_POSITIVE = false;
    public static final boolean CANCODER_CLOCKWISE_POSITIVE = false;
    public static final double CANCODER_OFFSET_ROTATIONS = 0.0;
    public static final double MIN_ANGLE_RADIANS = Double.NaN;
    public static final double MAX_ANGLE_RADIANS = Double.NaN;
    public static final double SUPPLY_CURRENT_LIMIT_AMPS = Double.NaN;
    public static final double STATOR_CURRENT_LIMIT_AMPS = Double.NaN;

    /** Only the pivot sensor settings are needed to watch the arm move by hand. */
    public static boolean hasValidSensorSettings() {
      return validCanId(CANCODER_CAN_ID)
          && !CAN_BUS.isBlank()
          && Double.isFinite(CANCODER_OFFSET_ROTATIONS)
          && Math.abs(CANCODER_OFFSET_ROTATIONS) <= 1.0;
    }

    /** The initial shell supports bounded travel inside the CANcoder's signed half-turn range. */
    public static boolean hasValidSettings() {
      return hasValidSensorSettings()
          && validCanId(MOTOR_CAN_ID)
          && MOTOR_CAN_ID != CANCODER_CAN_ID
          && positiveFinite(MOTOR_ROTATIONS_PER_ARM_ROTATION)
          && Double.isFinite(MIN_ANGLE_RADIANS)
          && Double.isFinite(MAX_ANGLE_RADIANS)
          && MIN_ANGLE_RADIANS > -Math.PI
          && MAX_ANGLE_RADIANS < Math.PI
          && MIN_ANGLE_RADIANS < MAX_ANGLE_RADIANS
          && positiveFinite(SUPPLY_CURRENT_LIMIT_AMPS)
          && positiveFinite(STATOR_CURRENT_LIMIT_AMPS);
    }

    private static boolean validCanId(int id) {
      return id >= 0 && id <= 62;
    }

    private static boolean positiveFinite(double value) {
      return Double.isFinite(value) && value > 0;
    }

    private ArmHardware() {}
  }

  /** An illustrative virtual arm, NOT measurements of the mechanical team's arm. */
  public static final class ArmSimulation {
    public static final double GEAR_REDUCTION = 100.0;
    public static final double LENGTH_METERS = 0.60;
    public static final double MASS_KILOGRAMS = 4.0;
    public static final double MIN_ANGLE_RADIANS = Math.toRadians(-45);
    public static final double MAX_ANGLE_RADIANS = Math.toRadians(90);
    public static final double INITIAL_ANGLE_RADIANS = 0.0;

    private ArmSimulation() {}
  }
}
