# WPILib 2027 and Systemcore

This branch builds on **WPILib 2027 alpha 8**, the release 971 is using, so students on both teams see
the same API names. The code builds, passes its unit tests and runs a scripted sim match.
**It has not run on a Systemcore yet.** The checks that need one are listed below.

| Piece | Version |
|---|---|
| GradleRIO / WPILib | 2027.0.0-alpha-8 (Java 25, Gradle 9.4.1) |
| Phoenix 6 | 26.70.0-alpha-2 |
| AdvantageKit | 27.0.0-alpha-7 |
| Limelight | LimelightLib 2, 2027.1.9-alpha7 |
| BLine | 2027.0.0-beta.3 |
| maple-sim | no 2027 release; switched off |

To build outside the WPILib VS Code, point `JAVA_HOME` at a Java 25 JDK. The WPILib alpha 8
installer includes one.

## What changed from 2026

| 2026 | 2027 |
|---|---|
| `edu.wpi.first...` | `org.wpilib...` (commands are `org.wpilib.command2`) |
| `ChassisSpeeds`, `vxMetersPerSecond` | `ChassisVelocities`, `vx` |
| `SwerveModuleState`, `speedMetersPerSecond` | `SwerveModuleVelocity`, `velocity` |
| CTRE `getState().Speeds`, `ApplyRobotSpeeds` | `getState().Velocity`, `ApplyRobotVelocity` |
| `Rotation2d.kZero`, `Alliance.Blue` | `Rotation2d.ZERO`, `Alliance.BLUE` |
| `DriverStation.isDisabled()`, `.getAlliance()` | `RobotState.isDisabled()`, `MatchState.getAlliance()` |
| `new Alert(text, type)` | `new Alert(id, text, level)`; the id must be unique |
| `SendableChooser`, `SmartDashboard.putData` | `Selectable`, `Tunables.publish` |
| controller `back()`, `start()` | `view()`, `menu()` |
| test mode, `testInit` | utility mode, `utilityInit` |
| `robotInit()` | gone; use the constructor |
| `LimelightHelpers.java` copied into the repo | Limelight's library, from `vendordeps/` |
| USB log in `/media/sda1/` | `/U/logs/` |

Changes that compile but behave differently:

- `ChassisVelocities` and `SwerveModuleVelocity` methods such as `optimize` **return** a new value
  instead of changing the object. Ignoring the result does nothing.
- WPILib's controllers apply their own 0.1 stick deadband. `RobotContainer` sets it to 0 because
  `StickShaping` has its own.
- `Translation2d.getAngle()` returns an `Optional`; it is empty for a zero vector.
- Limelight camera positions are now y **left**, like WPILib. They were y right.
- Vision timestamps are no longer converted. WPILib, NetworkTables and Phoenix share one clock
  (measured in simulation on macOS: within about 0.1 ms).

## To decide or check on a real Systemcore

1. **CAN bus.** `TunerConstants.kCANBus` is still the CANivore named "Turret" from the 2026 robot. To
   use one of Systemcore's own CAN ports, regenerate in Tuner X, or use `new CANBus(CANPort.CAN_S0)`.
2. **PDH.** `Robot.kPowerBus` assumes the PDH is on CAN_S0. Check `Power/TotalCurrent` is not 0 while
   driving.
3. **USB log.** With a stick in, a file appears in `/U/logs`. With none, the dashboard shows the red
   "NO LOG IS BEING RECORDED" alert.
4. **Vision timing.** Drive at speed past tags and compare `Vision/Poses` with `Drive/OdometryPose` in
   AdvantageScope. They should agree while moving, not only when stopped.
5. **Camera mounting.** Do the known-pose test in [vision.md](vision.md), because the y sign changed.
   Limelights need firmware that works with LimelightLib 2.
6. **Swerve config check.** `Drive/Config/Verified` turns true.

## The log analyzer

The [9584-log-analyzer](https://github.com/frc971/9584-log-analyzer) reads both 2026 and 2027 logs. The
2027 support is on its `wpilib-2027-logs` branch until that is merged. It has only been checked on
simulation logs, so run it on the first log from a real Systemcore and check the report makes sense.

Our own signal names are unchanged. What differs in a 2027 log:

- Brief Driver Station drops are not counted. The report says "not available", which means unknown,
  not zero.
- The robot's clock does not start near 0, so report times count from the start of the log.
- `python analyze.py fetch --systemcore` copies the newest log off the robot. Not yet tried on a real one.

## Turning maple-sim back on

Simulation uses CTRE's own swerve model for now, which has no wheel slip and no field to collide with.
The maple-sim code, with its tuned simulation steer gains, is still in `subsystems/drive/sim/` but is
not compiled. When maple-sim releases for 2027:

1. Add its vendordep and delete the `sourceSets.main.java.exclude` line in `build.gradle`.
2. Port the two files in `subsystems/drive/sim/` using the table above.
3. Bring back the hooks in `Drivetrain.java`. `git log -p -- src/main/java/frc/robot/subsystems/drive/Drivetrain.java`
   shows them: `regulateModuleConstantsForSimulation`, `startMapleSim` and the `updateSimState` override.
4. Point `RobotContainer.getSimTruePose` at maple-sim's pose.

## Moving to the beta or kickoff release

Expect mostly renames again, plus one real change: **the field origin moves from the blue corner to
the center of the field** (2027.1 beta and later). Alpha 8 still uses the blue corner. That affects:

- Path files in `src/main/deploy/autos/paths/`, which need converting.
- `VisionFilter`'s on-field and field-center rules.
- `Drivetrain.kSimStartPose`, and the poses in `SimSmoke` and the unit tests.
- Which Limelight pose we ask for (`MT1_WPIBLUE`, `MT2_WPIBLUE`).
- The analyzer's field checks.

Check each vendor library has a matching release before moving, and move when 971 does.

## Every season, whatever the hardware

- Regenerate the drivetrain in Tuner X and copy `generated/TunerConstants.java`,
  `subsystems/CommandSwerveDrivetrain.java` and `SwerveTelemetry.java` over the old ones. Do not edit
  them; team changes go in `Drivetrain` and `SwerveConfigOverrides`.
- Camera positions and names in `Constants.VisionConstants`.
- The field: `Constants.Field` uses WPILib's default field, which updates with WPILib, and the vision
  filter's field size follows it.
- BLine: robot size and the default speed/acceleration limits in
  `src/main/deploy/autos/config.json`, and the season's paths in `src/main/deploy/autos/paths/`.
- `docs/analyzer-robot.toml`: CAN IDs, limits, camera names, field size. Copy it to the analyzer.
