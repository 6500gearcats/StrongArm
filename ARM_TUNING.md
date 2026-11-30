# StrongArm pivot tuning

Tune **kG → kP → kD → kV** in Elastic. Keep a record of the last good values
so you can roll back one change at a time.

## 1. Set up the test

- Support the arm when enabling or stopping, and keep the travel area clear.
  Retract the elevator, fix the wrist, and keep the same payload throughout the
  test. With the arm physically horizontal, verify **Pivot angle (°)** reads
  near 0°. The reading should increase when you raise the arm. Correct the CANcoder
  calibration before tuning if either check fails.
- In Elastic, use **File → Open Layout** to load [arm-tuning.json](arm-tuning.json).
  Connect to the roboRIO, or to localhost for desktop simulation.
- Enable teleop and **tap Start**. **Arm Tuning Active** turns green and the pivot
  holds 0°. Tap **Start** again to stop and restore normal controls. While tuning
  is active, the regular pivot, SysId, elevator, and wrist controls are suspended.
- To edit a value, type it into its field and click the **Submit arrow** beside
  it. Check **Tuning status** for the accepted value. Submit one change at a time.
  The robot keeps accepted values until its program restarts. Each new Start session
  begins at 0°, even if a custom target was entered earlier.

| Input | Action |
| --- | --- |
| D-pad Left | Hold horizontal (0°) |
| D-pad Down / Up | Hold A / B, initially −5° / +15° |
| D-pad Right | Alternate A and B every five seconds. Tap again to hold the current target. |
| Submit **Target (°)** | Hold a custom angle |

Any manual target selection ends alternation. Edit **A (°)** and **B (°)** to
keep the moves comfortably inside the available travel. The robot clamps targets
to its configured limits. If the arm moves unexpectedly, tap Start to stop the
session or disable from the Driver Station. A disconnect, invalid feedback, or
controller configuration fault also ends the session.

## 2. Set kG at horizontal

**kG** supplies the voltage needed to counter gravity at horizontal. Submit
**kG (V) = 0**, keep the initial **kP**, and select 0° with D-pad Left. Wait until
the arm is stationary near horizontal and the motor is holding its full weight.
Read the signed **Applied volts (V)** and submit that number as **kG (V)**. For
example, a steady reading of +0.46 V gives an initial kG of 0.46 V.

Watch **Pivot angle (°)**. The arm should settle closer to 0°. Check it again
after approaching from both above and below. If it consistently settles low
in both trials, increase kG slightly. If it consistently settles high, decrease
it slightly. If the stationary reading depends strongly on the direction of
approach, record both readings and check for friction or backlash before
chasing the difference with gains.

## 3. Set kP and kD on the same A/B move

Leave kG in place. Start with **kV = 0** and **kD = 0** for the first kP pass.
Use modest **Max velocity (°/s)** and **Max accel (°/s²)** settings. Tap D-pad Right
and compare **Measured angle** with **Profile angle** over several cycles. The
profile is the moving reference. **Active target** is the final angle for that move.

1. **kP** corrects position error. Increase it in small steps if measured angle
   consistently trails the profile. Back it down if the arm starts overshooting
   or oscillating. Keep a setting that follows the profile reasonably in both
   directions.
2. **kD** damps the response. If the arm still overshoots or rings as the profile
   reaches its endpoint, increase kD slightly and repeat the same move. Back it
   off if the response becomes sluggish or the motor starts to buzz or chatter.
   Use the smallest kD that gives a clean settle.

## 4. Set kV during the steady-speed part

**kV** supplies voltage in proportion to the profile velocity. Keep kG, kP, and
kD fixed. Compare **Measured velocity** and **Profile velocity** during the
flat part of the velocity trace. If the profile has no flat portion, lower
**Max velocity** or widen the A/B move within the available travel.

Raise **kV** a little if measured speed is consistently below the profiled speed
in magnitude during cruise. Lower it if the arm consistently runs ahead there.
Check both directions, comparing speeds in magnitude when moving down. A lag
that appears mainly during acceleration or braking calls for checking
**Max accel**. If the motor is voltage- or current-limited, lower the profile
demand and repeat the trial.

## 5. Save and verify

Record kG, kP, kD, kV, both profile limits, and the mechanism setup. Save
the accepted gains as `POSITION_KG`, `POSITION_KP`, `POSITION_KD`, and
`POSITION_KV` under `ArmControl` in [Constants.java](src/main/java/frc/robot/Constants.java). The gain fields already use the project's units. Use
`Math.toRadians(value)` for the two profile limits copied from Elastic.
StrongArm handles the conversion from radians to Phoenix rotations.

Normal pivot moves use Motion Magic slot 0 and hold the selected target after
settling. When transferring gains, verify the normal moves after deploying. Slot 0 also uses
its configured kS and gravity-angle offset, which were zero during live tuning.
Confirm the result with representative moves in each direction and recheck
tracking with the payload and extension positions you expect to run.

[WPILib arm feedforward model](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/introduction.html#arm-identification)
