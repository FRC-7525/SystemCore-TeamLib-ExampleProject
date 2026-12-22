# SystemCore Getting Started

This is a 2027 WPILib Java robot project using the PioneersLib state-machine framework and AdvantageKit logging. It is designed for FRC teams to explore subsystem states, tuning, characterization, simulation, and OpModes.

## Project overview

The robot is organized into one small runtime loop and several independent subsystems:

- `Robot` starts logging and refreshes Phoenix status signals.
- `Supersystem` applies test controls, updates each subsystem, and then runs output phases.
- `Manager` coordinates normal scoring behavior.
- `TestControls` owns port-3 tuning and SysId controller inputs.
- Subsystems use named states such as `IDLE`, `L2`, `INTAKING`, and `SYSID_DYNAMIC_FORWARD`.

For a subsystem, the typical flow is:

1. Read sensor values in `periodic()`.
2. Let the state action calculate the desired output.
3. Send the output to the `IOReal`, `IOSim`, or replay implementation.

## 2027 OpModes

OpModes are selected from the Driver Station. They control which behavior family is active.

| OpMode | Purpose |
|---|---|
| Competition | Enables normal scoring and manager triggers. |
| Tune Elevator / Drive / Coraler / Passthrough | Enables that subsystem's tuning. |
| Tune All Subsystems | Enables all subsystem tuning. |
| SysId Elevator / Drive | Enables matching held port-3 characterization controls. |
| SysId All | Enables both SysId controller families. |

OpModes set an `OpModeContext.Scope`; this scope protects normal robot triggers from running during tuning or characterization.

## Port-3 test controls

Port-3 is a test controller. It only works when the robot is enabled and the matching OpMode scope/tuning flag is active.

### SysId

- A / B: Elevator quasistatic forward / reverse
- X / Y: Elevator dynamic forward / reverse
- D-pad up / down: Drive quasistatic forward / reverse
- D-pad left / right: Drive dynamic forward / reverse

Release the held button to restore the mechanism's previous state.

### Tuning overrides

- Left bumper: Elevator setpoint override
- Right bumper: Coraler voltage override
- Left-stick press: Passthrough voltage override

All override voltages are bounded before reaching the motor IO layer. These controls are safety tools, not competition controls.

## Simulation and hardware modes

`GlobalConstants.ROBOT_MODE` selects the subsystem IO implementation:

- `REAL`: real TalonFX, sensors, and vision hardware.
- `SIM`: desktop simulation models and simulated devices.
- `REPLAY`: replay recorded AdvantageKit inputs without issuing real outputs.

Always verify `ROBOT_MODE` and mechanism safety limits before deployment.

## Tests

Tests live in `src/test/java/` and use JUnit 5 plus WPILib HAL/DriverStation/controller simulation primitives.

The suite checks broad behavior rather than individual private method lines:

- OpMode scope and runtime tuning/SysId flag isolation
- Disabled and enabled robot behavior
- Held test-control application and restoration
- Competition trigger gating outside the Competition OpMode
- Emergency test-state cleanup
- Manager/scoring state-to-subsystem mappings
- Normal coraler and passthrough voltage mappings

### Run tests

```sh
./gradlew test
```

A detailed JUnit report is written to:

```text
build/reports/tests/test/index.html
```

The HTML report can be opened in a browser after a failed or completed test run.

### Clean rebuild

If generated AdvantageKit sources or VS Code stale build data behave unexpectedly:

```sh
./gradlew clean build
./gradlew test
```

## Robot simulation

Use the VS Code Gradle tasks to build and run the desktop robot simulation. The simulation Driver Station is configured by this project and can enable Utility, Teleop, or Autonomous OpModes.

Before hardware testing:

1. Select a simulation-safe OpMode.
2. Verify elevator soft limits and physical clearances.
3. Confirm elevator PID gains are tuned and safe.
4. Enable test controls only while the mechanism is clear.
5. Release the test button or disable the robot immediately after use.

## Build

```sh
./gradlew build
```

## Logs and debugging

AdvantageKit writes logs to `/U/logs` and publishes to NetworkTables. In simulation, use the AdvantageScope and OutlineViewer tools to inspect subsystem states, inputs, and requested outputs.
