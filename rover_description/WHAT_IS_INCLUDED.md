# What is included in this export

This inventory describes the generated physical branches before mission filtering.
Modeled means links/joints were generated; it does not mean a hardware driver,
sensor simulation, or calibrated dynamics is available. It is a processing-time snapshot.

## Detected and modeled

- **ROVER BODY** — detected and modeled (1 links).
  Canonical links: `base_link`.
- **WHEELS** — detected and modeled (4 links).
  Canonical links: `back_left_wheel_link`, `back_right_wheel_link`, `front_left_wheel_link`, `front_right_wheel_link`.
- **STEERING** — detected and modeled (4 links).
  Canonical links: `back_left_steering_link`, `back_right_steering_link`, `front_left_steering_link`, `front_right_steering_link`.
- **ARM** — detected and modeled (6 links).
  Canonical links: `elbow_pitch_link`, `elbow_roll_link`, `shoulder_pitch_link`, `shoulder_yaw_link`, `wrist_pitch_link`, `wrist_roll_link`.

## Not detected and not modeled

- **BOGIE / SUSPENSION** — not detected; no physical subsystem generated.
- **DIFFERENTIAL BAR** — not detected; no physical subsystem generated.
- **DRILL** — not detected; no physical subsystem generated.
- **PAYLOAD** — not detected; no physical subsystem generated.
- **AUTONOMY MODULE** — not detected; no physical subsystem generated.
- **CAMERA MAST** — not detected; no physical subsystem generated.
- **ANTENNA TOWER** — not detected; no physical subsystem generated.
- **OTHER MAST** — not detected; no physical subsystem generated.
- **ANTENNA** — not detected; no physical subsystem generated.
- **CAMERA** — not detected; no physical subsystem generated.
- **SIL** — not detected; no physical subsystem generated.

The SIL logical fallback does not count as a modeled physical light or antenna tower.

## Unclassified parts

None.

## Mission availability [metadata.yaml]

These are the saved mission switches at processing time. `mast:=true/false` can override the mast choice.

### ERC_Science

Enabled: arm, drill, payload, mast.
Hidden: autonomy.
Available physical subsystems: ROVER BODY, WHEELS, STEERING, ARM.

### ERC_Arm

Enabled: arm, drill, payload, mast.
Hidden: autonomy.
Available physical subsystems: ROVER BODY, WHEELS, STEERING, ARM.

### ERC_Autonomy

Enabled: arm, drill, payload, autonomy, mast.
Hidden: none.
Available physical subsystems: ROVER BODY, WHEELS, STEERING, ARM.

### URC_Science

Enabled: payload, mast.
Hidden: arm, drill, autonomy.
Available physical subsystems: ROVER BODY, WHEELS, STEERING.

### URC_Arm

Enabled: arm, mast.
Hidden: drill, payload, autonomy.
Available physical subsystems: ROVER BODY, WHEELS, STEERING, ARM.

### URC_Autonomy

Enabled: autonomy, mast.
Hidden: arm, drill, payload.
Available physical subsystems: ROVER BODY, WHEELS, STEERING.

## Functionality limits

- HIGH meshes, cylinders and hybrid (HIGH visuals, cylinder collisions) are available; LOW decimation is not implemented.
- Hardware definitions are generated, but real motor plugins/CAN assignments need configuration.
- Sensor drivers, simulated SIL, swerve chassis commands and odometry are not implemented here.
- Read `processing_report.json` for joint bindings and `name_map.json` for CAD-to-output names.
