package frc.robot;

/** Settings live here so students can find the values used by each lesson. */
public final class Constants {
  public static final double LOOP_PERIOD_SECONDS = 0.020;

  private Constants() {
  }

  public static final class Operator {
    public static final int CONTROLLER_PORT = 0;
    public static final double STICK_DEADBAND = 0.10;

    private Operator() {
    }
  }

  public static final class ElevatorConfig {
    public static final int MOTOR_CAN_ID = 14;
    public static final double MANUAL_MAX_VOLTS = 4.0;
    public static final double RETRACTED_ROTATIONS = 0.0;
    public static final double EXTENDED_ROTATIONS = 84.0;
    public static final double FULL_EXTENSION_CM = 34.8;
    // Verify positive voltage extends the installed mechanism.
    public static final boolean MOTOR_CLOCKWISE_POSITIVE = true;

    private ElevatorConfig() {
    }
  }

  public static final class WristConfig {
    public static final int MOTOR_CAN_ID = 15;
    public static final double MANUAL_VOLTS = 0.5;
    public static final boolean MOTOR_CLOCKWISE_POSITIVE = true;

    private WristConfig() {
    }
  }

  public static final class ArmControl {
    public static final double MANUAL_MAX_VOLTS = 4.0;
    public static final double POSITION_NUDGE_RADIANS = Math.toRadians(30);
    public static final double POSITION_MAX_VELOCITY_RADIANS_PER_SECOND = Math.toRadians(30);
    public static final double POSITION_MAX_ACCELERATION_RADIANS_PER_SECOND_SQUARED = Math.toRadians(60);
    public static final double POSITION_TOLERANCE_RADIANS = Math.toRadians(1);
    public static final double POSITION_SETTLE_SPEED_RADIANS_PER_SECOND = Math.toRadians(5);
    public static final double POSITION_REFERENCE_TOLERANCE_RADIANS = Math.toRadians(0.1);
    public static final double POSITION_REFERENCE_SETTLE_SPEED_RADIANS_PER_SECOND = Math.toRadians(0.5);
    // SysId Arm analysis in radians, with Default Position feedback gains.
    public static final double POSITION_KS = 0.72822;
    public static final double POSITION_KG = 0.72807;
    public static final double POSITION_KV = 1.233;
    public static final double POSITION_KA = 2.3222;
    public static final double POSITION_KP = 1.8754;
    public static final double POSITION_KD = 0.0;
    public static final double GRAVITY_ANGLE_OFFSET_RADIANS = -0.077427;
    public static final double MAX_OUTPUT_VOLTS = 12.0;
    public static final double SYSID_RAMP_VOLTS_PER_SECOND = 0.35;
    public static final double SYSID_STEP_VOLTS = 1.1;
    public static final double SYSID_TIMEOUT_SECONDS = 7.0;
    public static final double MAX_FEEDBACK_AGE_SECONDS = 0.10;

    private ArmControl() {
    }
  }

  /**
   * TODO: replace EVERY unknown setting using the actual mechanism before
   * commissioning.
   *
   * <p>
   * NaN and -1 deliberately mean "unknown". Simulation does not use these values.
   * Positive
   * voltage and positive CANcoder rotation must both raise the arm; zero angle is
   * horizontal.
   */
  public static final class ArmHardware {
    public static final boolean COMMISSIONED = true;
    public static final int MOTOR_CAN_ID = 12;
    public static final int CANCODER_CAN_ID = 13;
    public static final String CAN_BUS = "rio";
    public static final double MOTOR_ROTATIONS_PER_ARM_ROTATION = 1.0;
    public static final boolean MOTOR_CLOCKWISE_POSITIVE = true;
    public static final boolean CANCODER_CLOCKWISE_POSITIVE = false;
    public static final double CANCODER_OFFSET_ROTATION = -0.276;
    public static final double MIN_ANGLE_RADIANS = -Math.toRadians(90.0);
    public static final double MAX_ANGLE_RADIANS = Math.toRadians(100);
    public static final double SUPPLY_CURRENT_LIMIT_AMPS = 50.0;
    public static final double STATOR_CURRENT_LIMIT_AMPS = 50.0;

    /**
     * The initial shell supports bounded travel inside the CANcoder's signed
     * half-turn range.
     */
    public static boolean hasValidSettings() {
      return validCanId(MOTOR_CAN_ID)
          && validCanId(CANCODER_CAN_ID)
          && MOTOR_CAN_ID != CANCODER_CAN_ID
          && !CAN_BUS.isBlank()
          && positiveFinite(MOTOR_ROTATIONS_PER_ARM_ROTATION)
          && Double.isFinite(CANCODER_OFFSET_ROTATION)
          && Math.abs(CANCODER_OFFSET_ROTATION) <= 1.0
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

    private ArmHardware() {
    }
  }

  /**
   * An illustrative virtual arm, NOT measurements of the mechanical team's arm.
   */
  public static final class ArmSimulation {
    public static final double GEAR_REDUCTION = 100.0;
    public static final double LENGTH_METERS = 0.60;
    public static final double MASS_KILOGRAMS = 4.0;
    public static final double MIN_ANGLE_RADIANS = Math.toRadians(-90);
    public static final double MAX_ANGLE_RADIANS = Math.toRadians(90);
    public static final double INITIAL_ANGLE_RADIANS = 0.0;
    public static final double POSITION_KP = 5.0;
    public static final double POSITION_KI = 3.0;

    private ArmSimulation() {
    }
  }
}
