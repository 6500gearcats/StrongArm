# Repository Guidelines

## Project Structure & Module Organization

StrongArm is GearCats 6500’s WPILib training robot for an arm pivot, telescoping elevator, and rotating wrist. Production Java lives in `src/main/java/frc/robot/`. `Robot` manages the scheduler and mode transitions, `RobotContainer` binds controller inputs, and `Constants` holds hardware and simulation settings. Mechanism code and its hardware and simulation IO implementations live in `subsystems/`. Tests mirror the production packages in `src/test/java/frc/robot/`. Vendor dependency descriptors live in `vendordeps/`. The root `arm-tuning.json` is the Elastic dashboard layout documented in `ARM_TUNING.md`.

## Build, Test, and Development Commands

Use the 2026 WPILib Java 17 JDK and the checked-in Gradle wrapper. Set `JAVA_HOME` to the WPILib JDK if needed. On Windows, use `gradlew.bat`.

- `./gradlew build` compiles robot code, runs tests, and packages the robot JAR.
- `./gradlew test` runs the desktop test suite.
- `./gradlew simulateJava` starts the desktop simulator. Add `-Pheadless` for a GUI-free startup check.
- `./gradlew deploy` deploys to team 6500’s roboRIO when connected. Follow the commissioning steps in `README.md` before enabling hardware.

## Coding Style & Naming Conventions

Match the existing Java style with two-space indentation, braces on the same line, `UpperCamelCase` types, `lowerCamelCase` methods and fields, and `UPPER_SNAKE_CASE` constants. Keep hardware access behind the subsystem IO interfaces and use the existing `IOTalonFX` and `IOSim` suffixes. Include units in measurement names, such as `angleRadians`, and preserve the pivot’s radians-based control and SysId data. Gradle configures no dedicated formatter or linter. Run `git diff --check` before submitting.

## Testing Guidelines

Use JUnit 5 and name test classes `*Test.java`. Reuse `RobotTestBase` for deterministic HAL timing and `FakeArmIO` for pivot control tests. Exercise affected behavior such as limits, faults, mode transitions, or SysId logging. Gradle sets no coverage threshold. Reports are in `build/reports/tests/test/`.

## Commit & Pull Request Guidelines

Recent commits use short, descriptive subjects, sometimes with a subsystem prefix. In pull requests, summarize the change and validation performed, link related issues when available, and include a screenshot for visible dashboard changes.
