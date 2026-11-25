# StrongArm

GearCats 6500's Java training robot has a Kraken-driven arm pivot with a 1:1 CANcoder,
a telescoping extension, and a rotating wrist. The extension and wrist each use a Kraken
X44 and report motor rotations. The pivot supports manual control, position moves, and
system identification (SysId).

The project uses WPILib / GradleRIO **2026.2.1**, Java **17**, Gradle **8.11**, and Phoenix
**26.1.0**. The included wrapper downloads Gradle when necessary. Install the 2026 WPILib tools
on each student's computer; no separate system Java installation is needed.

The pivot uses the hardware settings in `Constants.ArmHardware`. The extension uses its own
`Constants.ElevatorConfig` and runs independently of the pivot commissioning flag.

## Build and try it

Open this folder in **WPILib VS Code**, then run **WPILib: Build Robot Code** or
**WPILib: Simulate Robot Code** from the command palette. Select the simulation GUI.

On macOS/Linux, the equivalent terminal commands are:

```sh
export JAVA_HOME="$HOME/wpilib/2026/jdk"
./gradlew build
./gradlew simulateJava
```

On Windows use WPILib VS Code, or set `JAVA_HOME` to the installed WPILib JDK and run
`gradlew.bat build` / `gradlew.bat simulateJava`. The default Windows WPILib folder is
`C:\Users\Public\wpilib\2026`.

In the simulation GUI:

1. Drag your Xbox controller into **Joystick[0]**. A configured simulated joystick on USB 0
   also works: give it at least six axes and ten buttons, then edit their values.
2. Set the simulated Driver Station to **Teleoperated** and **Enabled**.
3. Try the controls below. The unpowered arm falls under gravity; the example arm is not
   a model of the mechanical team's final mechanism.
4. In **NetworkTables**, expand `/SmartDashboard/Arm` for angle, velocity, voltage, current,
   connection status, and configuration status. Display `Arm/Mechanism` as a Mechanism2d
   widget in Elastic or AdvantageScope to see the moving arm.

For a GUI-free startup check, use `./gradlew simulateJava -Pheadless` and stop with Ctrl+C.
There is no autonomous motion, and the controller bindings only operate in enabled teleop.

### If VS Code stays on “Importing projects”

The VS Code simulator command also needs the Java language server to finish importing the
project. A successful terminal build does not confirm that editor service is working.

In WPILib VS Code's user settings, use the installed **2026 WPILib JDK** for
`java.jdt.ls.java.home` and the default `JavaSE-17` entry in `java.configuration.runtimes`.
This project's settings disable automatic JDK discovery so the editor uses the configured
runtimes instead of adding unrelated installations.

Check **Output -> Language Support for Java** when import stalls. On macOS, an obsolete
`JavaAppletPlugin` runtime can cause `Bad CPU type in executable` and a language-server
initialization failure. Changing `JAVA_HOME` in a terminal does not remove that cached runtime.
Its entry must be removed from the affected Java workspace cache with that VS Code window
closed; back up the cache preferences before repairing them. Once repaired, reopen the project
and wait for **Java: Ready** before running **WPILib: Simulate Robot Code**.

## Live pivot tuning in Elastic

Follow the [pivot tuning guide](ARM_TUNING.md) to tune kG, kP, kD, and kV live.
Open [arm-tuning.json](arm-tuning.json) in Elastic, enable
teleop, and tap **Start** to hold 0°. Tap **Start** again to stop and restore
normal controls.

## Controls

| Hold | Action |
| --- | --- |
| Right stick Y alone | Extend up to +4 V or retract down to −4 V. Center commands 0 V. |
| X | Rotate the wrist clockwise at +4 V |
| B | Rotate the wrist counterclockwise at −4 V |
| Left bumper + left stick Y | Manual jog; stick up raises the arm |
| Left bumper + tap Y | Raise the pivot target by 30° and hold it |
| Left bumper + tap A | Lower the pivot target by 30° and hold it |
| Right bumper + Y | SysId quasistatic forward: gradually increasing positive voltage |
| Right bumper + A | SysId quasistatic reverse: gradually increasing negative voltage |
| Right bumper + B | SysId dynamic forward: positive voltage step |
| Right bumper + X | SysId dynamic reverse: negative voltage step |
| Release the right bumper or a SysId test button | Stop the SysId test |

The right stick uses a 0.10 deadband, then scales linearly to full voltage. It works while
the left stick controls the pivot. Holding the right bumper stops the extension for pivot
SysId. Disconnecting the controller or leaving enabled teleop also stops elevator output.

The wrist uses CAN ID 15 on the roboRIO bus. Hold exactly one of X or B to rotate it.
Holding both buttons or releasing both stops the wrist. The right bumper reserves X and B
for pivot SysId and stops the wrist. SmartDashboard shows signed motor turns since program
startup at `Wrist/MotorRotations`. Briefly tap X to verify clockwise motion on the installed
wrist. If reversed, change `WristConfig.MOTOR_CLOCKWISE_POSITIVE`.

**Extension calibration.** Fully retract the extension before starting or restarting the
robot program. At startup the Talon FX sets its motor position to zero. Confirm that
`Elevator/MotorRotations` reads 0 on SmartDashboard while disabled. Disabling and
re-enabling preserves this reference.

Briefly jog the right stick up at low output to verify extension. If the motor drives
toward the retracted stop, release the stick and reverse
`ElevatorConfig.MOTOR_CLOCKWISE_POSITIVE`. The elevator permits travel from **0 to 84
motor rotations**, corresponding to **0 to 34.8 cm** of extension. SmartDashboard shows
the linearly calibrated distance at `Elevator/ExtensionCm` (42 rotations = 17.4 cm).
At either limit, the controller blocks further motion in that direction and allows
the right stick to drive back into range.

Tap Y or A while holding left bumper. The pivot keeps moving toward the selected angle
after you release both buttons, then actively holds it. The first tap starts from the
measured angle. Later taps adjust the previous target within the travel limits. Jogging
with left bumper and left stick clears the target. Pressing right bumper, entering live
tuning, leaving enabled teleop, losing the controller, or a pivot feedback or control
fault also clears the normal target.
`Arm/TargetDegrees` shows the final target, `Arm/PositionSetpointDegrees` shows
the profiled angle, and `Arm/PositionMoveActive` stays true while the controller holds a target.
On the real arm, the roboRIO sends the final angle to the Talon FX. Its Motion Magic
controller profiles the move and uses the pivot CANcoder for PD feedback with SysId
feedforward. The shared voltage limit and configured travel limits apply.
The fitted angle offset applies to gravity compensation. Compare
`Arm/AppliedVolts` with the angle and setpoint during a nudge.

Both bumpers together or multiple SysId face buttons stop the motion. Controller
disconnection also cancels the bound command. Each SysId run ends on release, a travel limit,
a feedback/configuration fault, leaving teleop, or timeout. After a run ends, release the
controls before starting another run.

SysId uses a **0.35 V/s** ramp, a **1.1 V** step, and a **5-second** timeout.
Joystick jog uses a **0.10 stick deadband** and a **4 V** maximum. Pivot voltage
requests also share the **12 V** limit in `Constants.ArmControl`.

**Zero voltage and brake mode do not actively hold an arm against gravity.** Support the
mechanism when enabling, disabling, releasing the bumper, or positioning it for a test.

## How the code fits together

```text
Main -> Robot -> CommandScheduler
          |
          +-> RobotContainer: controller bindings
                    |
                    +-> Elevator -> ElevatorIO (Kraken X44 or simulated rotor)
                    +-> Wrist -> KrakenIO (Kraken X44 or simulated rotor)
                    +-> Arm: pivot commands, limits, SysId, telemetry
                          |
                          +-> ArmIO
                               +-> ArmIOTalonFX: real Kraken + CANcoder
                               +-> ArmIOSim: gravity-enabled SingleJointedArmSim
```

- `Robot` starts WPILib/Driver Station logging and runs the scheduler every **20 ms**. Mode
  transitions cancel commands and stop all three motors.
- `Arm` owns the manual command, `sysIdQuasistatic(Direction)`, and `sysIdDynamic(Direction)`.
  Both control paths use the same voltage checks. The idle command continuously requests zero.
- `ArmIO.Inputs` contains measured angle, angular velocity, motor voltage, current, sample age,
  and readiness. Real hardware uses Talon FX measured voltage and CANcoder joint measurements.
- `Constants.ArmHardware` is the real commissioning sheet. `Constants.ArmSimulation` contains
  separate illustrative settings: a 0.60 m, 4 kg arm, 100:1 reduction, and -45 to +90 degree travel.

All behavior and SysId data use **radians**, **radians/second**, and **volts**. Dashboard angle
and velocity use degrees for readability. **Zero is horizontal; positive raises the arm.**
The 1:1 pivot CANcoder already measures joint rotation, so its readings must not be divided
by the motor reduction. The real IO converts Phoenix rotations to radians once.

## Commission the real mechanism

Do this with a mentor after the arm is assembled and supported. Until then leave
`ArmHardware.COMMISSIONED = false`.

1. Use **Phoenix Tuner X** to identify the motor and CANcoder, assign distinct CAN IDs, and
   install firmware compatible with Phoenix 26.1.0. Both devices must share the configured
   CAN bus; the default is the roboRIO's `rio` bus.
2. Fill in **every** `ArmHardware` setting: IDs, motor rotations per arm rotation, motor
   direction, CANcoder direction, magnet offset, min/max angle, and supply/stator current
   limits appropriate for the mechanism and wiring.
3. Verify sensor direction in Tuner X: moving the supported arm upward must increase angle.
   With the arm horizontal, calibrate the CANcoder magnet offset to zero and copy that offset
   into `CANCODER_OFFSET_ROTATIONS`. Do not copy an arbitrary startup position as zero.
4. Choose travel limits inside the mechanical stops, allowing stopping distance. This starter
   uses the CANcoder's signed **(-180, +180 degree)** range: the entire permitted travel must
   stay within it and must not cross the absolute encoder discontinuity. A mechanism requiring
   a different range needs its angle mapping adjusted before commissioning.
5. Verify motor direction with the mechanism supported and a low output using Tuner X. A
   positive voltage command must raise the arm. Stop Tuner's motor control before using this
   project. Motor direction and sensor direction are separate settings.
6. After verifying the settings, set `COMMISSIONED = true`, build, and deploy with WPILib VS
   Code or `./gradlew deploy` while connected to team 6500's robot. Reboot with the arm at a
   known angle and check the dashboard before jogging. Verify the measured voltage sign
   agrees with the configured positive arm direction before collecting SysId data.
7. Jog in both directions at low output. Confirm releasing controls stops powered motion,
   each software limit blocks farther outward motion, and movement back toward valid travel
   remains possible. Only then begin characterization.

Code applies CANcoder and Talon configuration on startup; changes made only in Tuner X will
be overwritten. Startup synchronizes CANcoder continuous position to its calibrated absolute
angle. The Talon uses **RemoteCANcoder** feedback, a 1:1 sensor-to-mechanism ratio, brake mode,
current limits, and forward/reverse controller soft limits. FOC is disabled; no Phoenix Pro
license is required.

The subsystem also checks travel and feedback every loop. Failed configuration, non-finite
measurements, missing devices, non-green magnet health, or samples older than **100 ms** lock
output and appear as dashboard alerts. Configuration failures require correction and robot
code restart; they are not retried while operating. A failed motor control request also
latches output off until restart. Soft limits stop powered motion, but cannot prevent an
unpowered arm from falling under gravity.

## Collect and analyze SysId data

1. Place the supported arm where the chosen direction has enough travel, then enable teleop.
   Take clear of the mechanism before applying power. Reposition between tests as necessary;
   manual jogs are outside the recorded SysId state intervals.
2. In one fresh recording, run each of the **four tests once**: quasistatic forward/reverse,
   dynamic forward/reverse. Hold its buttons only while the motion is useful. Stop before
   the mechanical limits; automatic limits/timeouts remain active. Discard runs that do not
   move enough, hit limits, have faults, or spend the useful motion current-limited.
3. Afterward disable. Use **WPILib: Start Tool -> DataLogTool** to retrieve the `.wpilog` file
   from the roboRIO (USB logs when available, otherwise onboard logs). Desktop simulation
   writes `.wpilog` files under `logs/` in the project folder. For a clean repeated attempt,
   restart the robot program / simulation so its new log contains one set of four tests.
4. Open **SysId**, choose **Arm** analysis, and load the `.wpilog`. Map these entries:

   | SysId input | Log entry | Units |
   | --- | --- | --- |
   | Test state | `sysid-test-state-arm` | string |
   | Voltage | `voltage-arm-motor-arm` | volts |
   | Position | `position-arm-motor-arm` | radians |
   | Velocity | `velocity-arm-motor-arm` | radians/second |

5. Check units, state segments, and fit diagnostics. Save the resulting **kS, kG, kV, kA** and
   the log with the actual mechanism settings. These gains belong to the characterized arm;
   simulation gains are only practice data. Keep radians when applying them in a later lesson.

The code logs **measured motor voltage**, not just the requested voltage. It explicitly writes
angular data in radians because WPILib's convenience angular logging methods convert values
to rotations. Logs are collected by the 20 ms robot loop; CTRE SignalLogger can be considered
later if higher-rate hardware measurements are needed.

Useful references: [WPILib SysId routines](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/creating-routine.html),
[loading data](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/loading-data.html),
and [Phoenix remote sensors](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/remote-sensors.html).

## Validate a change

```sh
./gradlew test
./gradlew build
git diff --check
```

JUnit tests use fake IO and a deterministic HAL clock to exercise controls, readiness locking,
directional limits, stale/invalid feedback, all four SysId waveforms, timeouts, cancellation,
and mode changes. Simulation tests exercise gravity and telemetry. A log test reads an actual
generated `.wpilog` and checks measured values, angular units, and all four test states. Test
reports are in `build/reports/tests/test/`; each test run writes its log to a fresh
`build/test-logs/run-*/arm-tests.wpilog` folder.

WPILib template/build infrastructure is covered by the included `WPILib-License.md`.
