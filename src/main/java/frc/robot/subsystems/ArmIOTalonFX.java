package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Radians;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MagnetHealthValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants.ArmControl;
import frc.robot.Constants.ArmHardware;

/**
 * Real Kraken and 1:1 pivot CANcoder. Construction is inert until settings are
 * commissioned.
 */
public class ArmIOTalonFX implements ArmIO {
  private static final double RADIANS_PER_ROTATION = 2 * Math.PI;
  private TalonFX motor;
  private CANcoder encoder;
  private StatusSignal<Angle> position;
  private StatusSignal<AngularVelocity> velocity;
  private StatusSignal<Voltage> voltage;
  private StatusSignal<Current> current;
  private StatusSignal<MagnetHealthValue> magnetHealth;
  private StatusSignal<Double> positionReference;
  private StatusSignal<Double> velocityReference;
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(false);
  private final MotionMagicVoltage positionRequest =
      new MotionMagicVoltage(0).withEnableFOC(false).withSlot(0).withUpdateFreqHz(0);
  private boolean configured;
  private boolean controlOK = true;
  private boolean positionControlActive;
  private String status = "Hardware output locked: complete ArmHardware settings and commissioning";

  public ArmIOTalonFX() {
    this(ArmHardware.COMMISSIONED);
  }

  ArmIOTalonFX(boolean commissioned) {
    if (!commissioned) {
      return;
    }

    CANBus bus = ArmHardware.CAN_BUS.equals("rio")
        ? CANBus.roboRIO()
        : new CANBus(ArmHardware.CAN_BUS);
    motor = new TalonFX(ArmHardware.MOTOR_CAN_ID, bus);
    encoder = new CANcoder(ArmHardware.CANCODER_CAN_ID, bus);
    motor.stopMotor();

    CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
    encoderConfig.MagnetSensor.SensorDirection = ArmHardware.CANCODER_CLOCKWISE_POSITIVE
        ? SensorDirectionValue.Clockwise_Positive
        : SensorDirectionValue.CounterClockwise_Positive;
    encoderConfig.MagnetSensor.MagnetOffset = ArmHardware.CANCODER_OFFSET_ROTATION;
    encoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
    StatusCode result = encoder.getConfigurator().apply(encoderConfig);
    if (!configurationSucceeded(result, "CANcoder configuration")) {
      return;
    }

    // Start continuous position at the calibrated absolute angle, never at an
    // arbitrary zero.
    var absolute = encoder.getAbsolutePosition().waitForUpdate(0.25);
    if (!configurationSucceeded(absolute.getStatus(), "CANcoder absolute position")) {
      return;
    }
    if (!configurationSucceeded(
        encoder.setPosition(absolute.getValue()), "CANcoder startup synchronization")) {
      return;
    }

    TalonFXConfiguration motorConfig = new TalonFXConfiguration();
    motorConfig.Voltage.PeakForwardVoltage = ArmControl.MAX_OUTPUT_VOLTS;
    motorConfig.Voltage.PeakReverseVoltage = -ArmControl.MAX_OUTPUT_VOLTS;
    motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    motorConfig.MotorOutput.Inverted = ArmHardware.MOTOR_CLOCKWISE_POSITIVE
        ? InvertedValue.Clockwise_Positive
        : InvertedValue.CounterClockwise_Positive;
    motorConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
    motorConfig.Feedback.FeedbackRemoteSensorID = ArmHardware.CANCODER_CAN_ID;
    motorConfig.Feedback.SensorToMechanismRatio = 1.0;
//    motorConfig.Feedback.RotorToSensorRatio = ArmHardware.MOTOR_ROTATIONS_PER_ARM_ROTATION;
    // SysId fit radians, but Phoenix's position loop uses mechanism rotations.
    motorConfig.Slot0.kP = ArmControl.POSITION_KP * RADIANS_PER_ROTATION;
    motorConfig.Slot0.kD = ArmControl.POSITION_KD * RADIANS_PER_ROTATION;
    motorConfig.Slot0.kS = ArmControl.POSITION_KS;
    motorConfig.Slot0.kV = ArmControl.POSITION_KV * RADIANS_PER_ROTATION;
    motorConfig.Slot0.kA = ArmControl.POSITION_KA * RADIANS_PER_ROTATION;
    motorConfig.Slot0.kG = ArmControl.POSITION_KG;
    motorConfig.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
    motorConfig.Slot0.withGravityArmPositionOffset(Radians.of(ArmControl.GRAVITY_ANGLE_OFFSET_RADIANS));
    motorConfig.MotionMagic.MotionMagicCruiseVelocity =
        ArmControl.POSITION_MAX_VELOCITY_RADIANS_PER_SECOND / RADIANS_PER_ROTATION;
    motorConfig.MotionMagic.MotionMagicAcceleration =
        ArmControl.POSITION_MAX_ACCELERATION_RADIANS_PER_SECOND_SQUARED / RADIANS_PER_ROTATION;
    motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    motorConfig.CurrentLimits.SupplyCurrentLimit = ArmHardware.SUPPLY_CURRENT_LIMIT_AMPS;
    motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    motorConfig.CurrentLimits.StatorCurrentLimit = ArmHardware.STATOR_CURRENT_LIMIT_AMPS;
    motorConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    motorConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    motorConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = ArmHardware.MIN_ANGLE_RADIANS / (2 * Math.PI);
    motorConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = ArmHardware.MAX_ANGLE_RADIANS / (2 * Math.PI);
    if (!configurationSucceeded(
        motor.getConfigurator().apply(motorConfig), "Talon FX configuration")) {
      return;
    }

    position = encoder.getPosition();
    velocity = encoder.getVelocity();
    voltage = motor.getMotorVoltage();
    current = motor.getStatorCurrent();
    magnetHealth = encoder.getMagnetHealth();
    positionReference = motor.getClosedLoopReference();
    velocityReference = motor.getClosedLoopReferenceSlope();
    configured = configurationSucceeded(
        BaseStatusSignal.setUpdateFrequencyForAll(
            100, position, velocity, voltage, current, magnetHealth,
            positionReference, velocityReference),
        "Status signal frequencies");
    if (configured) {
      status = "Hardware configured: Kraken + pivot CANcoder";
    }
  }

  private boolean configurationSucceeded(StatusCode code, String action) {
    if (!code.isOK()) {
      status = action + " failed: " + code;
      motor.stopMotor();
      return false;
    }
    return true;
  }

  @Override
  public void updateInputs(Inputs inputs) {
    inputs.configured = configured;
    inputs.configurationStatus = status;
    inputs.connected = false;
    inputs.feedbackAgeSeconds = Double.POSITIVE_INFINITY;
    inputs.positionSetpointRadians = Double.NaN;
    inputs.positionSetpointVelocityRadiansPerSecond = Double.NaN;
    if (!configured) {
      return;
    }

    StatusCode result = BaseStatusSignal.refreshAll(position, velocity, voltage, current, magnetHealth);
    inputs.angleRadians = position.getValueAsDouble() * 2 * Math.PI;
    inputs.encoderRotations = position.getValueAsDouble(); // MOTOR CONFIGURATION: 0.276 middle 0.0268 down 0.5280 up
    inputs.velocityRadiansPerSecond = velocity.getValueAsDouble() * 2 * Math.PI;
    inputs.appliedVolts = voltage.getValueAsDouble();
    inputs.currentAmps = current.getValueAsDouble();
    inputs.feedbackAgeSeconds = Math.max(
        Math.max(position.getTimestamp().getLatency(), velocity.getTimestamp().getLatency()),
        Math.max(
            Math.max(voltage.getTimestamp().getLatency(), current.getTimestamp().getLatency()),
            magnetHealth.getTimestamp().getLatency()));
    inputs.connected = result.isOK() && controlOK && magnetHealth.getValue() == MagnetHealthValue.Magnet_Green;
    if (positionControlActive) {
      boolean freshReference = BaseStatusSignal.refreshAll(positionReference, velocityReference).isOK()
          && positionReference.getTimestamp().getLatency() <= ArmControl.MAX_FEEDBACK_AGE_SECONDS
          && velocityReference.getTimestamp().getLatency() <= ArmControl.MAX_FEEDBACK_AGE_SECONDS;
      inputs.connected &= freshReference;
      if (freshReference) {
        inputs.positionSetpointRadians = positionReference.getValueAsDouble() * RADIANS_PER_ROTATION;
        inputs.positionSetpointVelocityRadiansPerSecond =
            velocityReference.getValueAsDouble() * RADIANS_PER_ROTATION;
      }
    }
  }

  @Override
  public void setVoltage(double volts) {
    positionControlActive = false;
    if (motor == null) {
      return;
    }
    if (configured && volts != 0.0) {
      controlOK = motor.setControl(voltageRequest.withOutput(volts)).isOK();
      if (!controlOK) {
        motor.stopMotor();
      }
    } else {
      motor.stopMotor();
    }
  }

  @Override
  public boolean configureTuning(TuningSettings settings) {
    if (!configured) {
      return false;
    }
    var slot = new Slot1Configs();
    slot.GravityType = GravityTypeValue.Arm_Cosine;
    slot.kP = settings.kP() * RADIANS_PER_ROTATION;
    slot.kD = settings.kD() * RADIANS_PER_ROTATION;
    slot.kV = settings.kV() * RADIANS_PER_ROTATION;
    slot.kG = settings.kG();
    if (!configurationSucceeded(motor.getConfigurator().apply(slot), "Tuning slot")
        || !applyProfile(settings.maxVelocity(), settings.maxAcceleration())) {
      return false;
    }
    positionRequest.withSlot(1);
    return true;
  }

  private boolean applyProfile(double velocity, double acceleration) {
    var profile = new MotionMagicConfigs();
    profile.MotionMagicCruiseVelocity = velocity / RADIANS_PER_ROTATION;
    profile.MotionMagicAcceleration = acceleration / RADIANS_PER_ROTATION;
    return configurationSucceeded(motor.getConfigurator().apply(profile), "Motion Magic profile");
  }

  @Override
  public boolean restoreNormalProfile() {
    positionRequest.withSlot(0);
    configured = configured && applyProfile(ArmControl.POSITION_MAX_VELOCITY_RADIANS_PER_SECOND,
        ArmControl.POSITION_MAX_ACCELERATION_RADIANS_PER_SECOND_SQUARED);
    return configured;
  }

  @Override
  public boolean setPosition(double angleRadians) {
    if (!configured || !controlOK) {
      return false;
    }
    controlOK = motor.setControl(positionRequest.withPosition(Radians.of(angleRadians))).isOK();
    positionControlActive = controlOK;
    if (!controlOK) {
      motor.stopMotor();
    }
    return controlOK;
  }

  @Override
  public void close() {
    if (motor != null) {
      motor.stopMotor();
      motor.close();
    }
    if (encoder != null) {
      encoder.close();
    }
  }
}
