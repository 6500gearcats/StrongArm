package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants.ArmControl;
import java.util.ArrayList;
import java.util.List;

/** Session-only dashboard settings and target selection. The arm command owns motor output. */
final class ArmTuning implements AutoCloseable {
  private final NetworkTable table =
      NetworkTableInstance.getDefault().getTable("SmartDashboard").getSubTable("Arm/Tuning");
  private final List<Field> fields = new ArrayList<>();
  private final Field kP, kD, kG, kV, velocity, acceleration, presetA, presetB, target;
  private boolean alternating;
  private boolean usingB;
  private double nextSwitch;
  private int previousPov;

  /** Keep the robot's publisher current without mistaking its own echoes for operator edits. */
  private final class Field {
    final String name;
    final DoubleEntry entry;
    double value;

    Field(String name, double initial) {
      this.name = name;
      entry = table.getDoubleTopic(name).getEntry(initial,
          PubSubOption.excludeSelf(true), PubSubOption.keepDuplicates(true));
      entry.readQueueValues();
      write(initial);
      fields.add(this);
    }

    void write(double number) {
      value = number;
      entry.set(number);
    }
  }

  ArmTuning(double initialP) {
    kP = new Field("kP", initialP);
    kD = new Field("kD", 0);
    kG = new Field("kG", 0);
    kV = new Field("kV", 0);
    velocity = new Field("MaxVelocityDegPerSec",
        Math.toDegrees(ArmControl.POSITION_MAX_VELOCITY_RADIANS_PER_SECOND));
    acceleration = new Field("MaxAccelerationDegPerSec2",
        Math.toDegrees(ArmControl.POSITION_MAX_ACCELERATION_RADIANS_PER_SECOND_SQUARED));
    presetA = new Field("PresetADegrees", -5);
    presetB = new Field("PresetBDegrees", 15);
    target = new Field("TargetDegrees", 0);
    setActive(false);
    status("Ready");
  }

  void readEdits(double minDegrees, double maxDegrees) {
    for (Field field : fields) {
      for (double number : field.entry.readQueueValues()) {
        if (!Double.isFinite(number)
            || ((field == velocity || field == acceleration) && number <= 0)) {
          field.write(field.value);
          status("Rejected " + field.name + " — previous value restored");
          continue;
        }
        if (field == target || field == presetA || field == presetB) {
          number = MathUtil.clamp(number, minDegrees, maxDegrees);
        }
        field.write(number);
        if (field == target) {
          setAlternating(false);
        }
        status(field.name + " = " + number);
      }
    }
  }

  ArmIO.TuningSettings settings() {
    return new ArmIO.TuningSettings(kP.value, kD.value, kG.value, kV.value,
        Math.toRadians(velocity.value), Math.toRadians(acceleration.value));
  }

  void begin(int pov) {
    previousPov = pov;
    target.write(0);
    setAlternating(false);
    setActive(true);
    status("Tuning");
  }

  void setActive(boolean active) {
    table.getEntry("Active").setBoolean(active);
    if (!active) {
      setAlternating(false);
    }
  }

  void status(String message) {
    table.getEntry("Status").setString(message);
  }

  private void setAlternating(boolean enabled) {
    alternating = enabled;
    table.getEntry("Alternating").setBoolean(enabled);
  }

  double targetRadians(int pov) {
    double now = Timer.getFPGATimestamp();
    if (pov != previousPov) {
      switch (pov) {
        case 270, 180, 0 -> {
          setAlternating(false);
          target.write(switch (pov) {
            case 180 -> presetA.value;
            case 0 -> presetB.value;
            default -> 0;
          });
        }
        case 90 -> {
          setAlternating(!alternating);
          usingB = false;
          nextSwitch = now + 5.0;
        }
        default -> { }
      }
      previousPov = pov;
    }
    if (alternating) {
      if (now >= nextSwitch) {
        usingB = !usingB;
        nextSwitch = now + 5.0;
      }
      double selected = usingB ? presetB.value : presetA.value;
      if (target.value != selected) {
        target.write(selected);
      }
    }
    return Math.toRadians(target.value);
  }

  @Override
  public void close() {
    for (Field field : fields) {
      field.entry.close();
    }
  }
}
