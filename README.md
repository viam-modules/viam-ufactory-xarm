
# Viam UFactory xArm Module

This is a [Viam module](https://docs.viam.com/how-tos/create-module/) for [UFactory's](https://www.ufactory.cc/) xArm 6, xArm 7, xArm 850, and Lite 6 collaborative arms.

> [!NOTE]
> For more information on modules, see [Modular Resources](https://docs.viam.com/registry/#modular-resources).

This module is particularly useful in applications that require an xArm to be operated alongside other resources (cameras, sensors, actuators, CV pipelines) offered by the [Viam Platform](https://www.viam.com/).

## Contents

- [Getting Started](#getting-started)
- [Configure your xArm](#configure-your-xarm)
  - [Attributes](#attributes)
  - [Networking](#networking)
  - [Trajectory Generator](#trajectory-generator)
  - [Using within a Frame System](#using-within-a-frame-system)
  - [Kinematics](#kinematics)
  - [Error Handling](#error-handling)
  - [Arm State](#arm-state)
  - [DoCommand Reference](#docommand-reference)
  - [Move Telemetry](#move-telemetry)
  - [UFactory Studio Proxy](#ufactory-studio-proxy)
- [Gripper payload defaults](#gripper-payload-defaults)
- [Gripper](#gripper)
- [Gripper Lite](#gripper-lite)
- [Vacuum Gripper](#vacuum-gripper)
- [Vacuum Gripper Lite](#vacuum-gripper-lite)
- [UFactory xArm Resources](#ufactory-xarm-resources)

## Getting Started

1. [Add a machine](https://docs.viam.com/set-up-a-machine/first-machine/) in the Viam app.
2. Navigate to the **CONFIGURE** tab of your machine's page.
3. Click the **+** icon next to your machine part and select **Configuration block**.
4. Search for and select `ufactory/xArm6`, `ufactory/xArm7`, `ufactory/xArm850`, or `ufactory/lite6`.
5. Click **Add to machine**, enter a name for your arm and click **Add to machine** once more.
6. Set the `host` attribute to your arm's IP address (found on the sticker on the control box).

## Configure your xArm

Copy and paste the following attributes into your JSON configuration:

```json
{
  "host": "0.0.0.0",
  "speed_degs_per_sec": 30
}
```

### Attributes

| Name | Type | Inclusion | Default | Description |
|------|------|-----------|---------|-------------|
| `host` | string | **Required** | — | IP address of the xArm. Found on the sticker on the control box. See [Networking](#networking) below. |
| `port` | int | Optional | `502` | TCP port for the arm's Modbus interface. |
| `speed_degs_per_sec` | float32 | Optional | `60` | Joint speed in degrees/second. Must be between `0.25` and `180`. |
| `acceleration_degs_per_sec_per_sec` | float32 | Optional | `381.67` | Joint acceleration in degrees/second². Must not exceed `1145`. |
| `collision_sensitivity` | int | Optional | `3` | Collision detection sensitivity from `0` (off) to `5`. Higher values trigger the emergency stop with less force. |
| `bad-joints` | []int | Optional | — | List of joint indices that cannot move. The arm will be configured to lock those joints at their current position on startup. |
| `motion` | string | Optional | `builtin` | Name of the motion service to use for `MoveToPosition` API calls. |
| `use_collision_meshes` | bool | Optional | `false` | When `true`, every link carries its collision mesh rather than the box bounding it. Plans slower and makes `GetKinematics` answers larger. `use_urdfs` still works as this with a warning. See [Kinematics](#kinematics). |
| `mesh_decimation_ratios` | []float64 | Optional | `0.1` each | With `use_collision_meshes`, the share of each link's mesh triangles kept, one entry per link in the model file's order, `0.1` for any link the list does not reach or says `0` for. Each value is in `[0, 1]`, `1` keeps every triangle, and a list longer than the links is an error. |
| `trajectory_generator` | object | Optional | — | Configuration for an external [trajectory generator](#trajectory-generator) ML model service. |
| `ufactory-studio-proxy` | bool | Optional | `false` | When `true`, starts a local reverse proxy to the arm's UFactory Studio web UI. See [UFactory Studio Proxy](#ufactory-studio-proxy). |
| `ufactory-studio-proxy-port` | int | Optional | `18333` | Local port for the Studio proxy. |
| `telemetry_enabled` | bool | Optional | `true` | Writes one [telemetry](#move-telemetry) file per move. Set `false` to turn it off, which also skips the connection to the controller's real-time port. |
| `telemetry_output_path` | string | Optional | `$VIAM_MODULE_DATA/telemetry` | Directory the telemetry files are written to. |

### Networking

#### Connecting using macOS

1. Connect an Ethernet cable between the arm's control box and a USB-C hub connected to your Mac.
2. Open **System Settings** → **Network**.
3. Click the USB-C device under "Other services." Ensure it shows a green indicator (not red/disconnected).
4. Click **Details...** → **TCP/IP**.
5. Set **Configure IPv4** to **Manually**.
6. Set the IP address to any address on the same subnet as the arm (e.g., if the arm is `192.168.1.2`, use `192.168.1.10`).
7. Set the Subnet Mask to `255.255.255.0` and click OK.
8. Verify with `ping <arm-ip>`. Use the arm's IP (from the control box sticker) in your Viam config — not the address you assigned to your Mac.

#### Connecting using Linux

1. Connect an Ethernet cable from the arm's control box to your machine.
2. Assign your machine an IP address on the same subnet as the arm:
```bash
sudo ip addr add 192.168.1.10/24 dev eth0
sudo ip link set eth0 up
```
3. Verify connectivity:
```bash
ping 192.168.1.2
```

> [!NOTE]
> Replace `eth0` with your actual Ethernet interface name (find it with `ip link show`) and replace `192.168.1.10`/`192.168.1.2` with addresses appropriate for your arm's subnet.

### Trajectory Generator

The `trajectory_generator` attribute connects the arm to an external ML model service (such as [trajex](https://github.com/viamrobotics/trajex)) for time-optimal trajectory generation. When configured, all `MoveThroughJointPositions` calls are routed through the service instead of the built-in interpolator.

```json
{
  "trajectory_generator": {
    "service": "my-trajex-service",
    "path_tolerance_delta_rads": 0.1,
    "waypoint_deduplication_tolerance_rads": 0.001
  }
}
```

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `service` | string | **Required** | Name of the ML model service. |
| `path_tolerance_delta_rads` | float64 | `0.1` | Maximum deviation from the straight-line path between waypoints, in radians. |
| `path_colinearization_ratio` | float64 | `0` (disabled) | Ratio used to merge nearly-collinear waypoints. |
| `waypoint_deduplication_tolerance_rads` | float64 | `0.001` | Waypoints closer than this value (in radians) are treated as duplicates and merged. |

### Using within a Frame System

To use your xArm alongside other components, add it to the frame system:

```json
"frame": {
    "parent": "world"
}
```

For an attached gripper, set its parent to the arm's name:

```json
{
  "name": "gripper",
  "api": "rdk:component:gripper",
  "model": "viam:ufactory:gripper",
  "attributes": {},
  "frame": {
    "parent": "my-xarm",
    "translation": { "x": 0, "y": 0, "z": 0 },
    "geometry": {
      "type": "box",
      "x": 110, "y": 160, "z": 240,
      "translation": { "x": 0, "y": 0, "z": 0 }
    },
    "orientation": {
      "type": "ov_degrees",
      "value": { "x": 0, "y": 0, "z": 1, "th": 0 }
    }
  }
}
```

### Kinematics

Each arm has a kinematic model file under `arm/kinematics`, one per hardware variant, built into the module binary and read by `GetKinematics` and the frame system. The file carries the arm's frames, its joint limits, and for every link that UFACTORY's URDF had a mesh for, which leaves the base xArm6's gripper mount on a sphere and the xArm7's flange bare, a reference to that STL under `arm/meshes`. The xArm6 and Lite 6 files also reference the GLB meshes the viewer shows, under `arm/3d_models`. An xArm6 that reports arm type code `1305` loads `xarm6_1305.json`, which differs from `xarm6.json` in its collision meshes only.

By default each link carries the box bounding its mesh rather than the mesh, which plans about as fast as the hand authored boxes did and keeps a `GetKinematics` answer small. `"use_collision_meshes": true` serves the meshes themselves, each decimated at startup to a conservative hull with a tenth of its triangles, or the share `mesh_decimation_ratios` gives, for tighter collision checking at about half again the planning time.

The configured `speed_degs_per_sec` and `acceleration_degs_per_sec_per_sec` become every joint's velocity and acceleration limits on the model, and a joint in `bad-joints` is locked to a degree either side of where it sits at startup, within the joint's range. A limit can only narrow what the file holds, so the motion service and any client plan within what the arm will accept, and a joint that reports a position outside its range fails the resource rather than being locked somewhere it is not. `move_hz` is published as the rate the arm expects joint positions at.

The `use_urdfs` attribute is gone with the URDF parsing it switched on. A config that still sets it gets the meshes and a warning.

The model files are the source and are edited in place, a limit in the JSON, a mesh path beside it. They were produced once from the module's SVA documents and UFACTORY's URDFs by a generator that lives in the history at commit 882406c, should new geometry ever have to be merged the same way.

### Error Handling

When a collision or other fault occurs, the arm enters an error state and will not accept motion commands. The driver attempts to clear transient errors automatically on each command, including reads such as joint positions. Each automatic clear is logged as a warning, so a fault cleared in the background still shows up in the logs.

After an emergency stop is released, the next move, `Stop`, or manual-mode change re-enables the servos, which releases the joint brakes.

A collision (overcurrent error) requires manual intervention:

1. Remove any obstacles causing the collision.
2. Clear the error using `DoCommand` (Go):
```go
xArmComponent.DoCommand(context.Background(), map[string]interface{}{"clear_error": true})
```
Or via Python SDK:
```python
await arm.do_command({"clear_error": True})
```
3. The arm will return to normal operation automatically.

To inspect current arm state or error codes:
```go
// Get current arm state
resp, _ := xArmComponent.DoCommand(context.Background(), map[string]interface{}{"get_state": true})
// resp["state"] contains raw state bytes

// Get current error code
resp, _ := xArmComponent.DoCommand(context.Background(), map[string]interface{}{"get_error": true})
// resp["error info"] contains raw error bytes
```

### Arm State

The module reads the arm's mode, state, error codes, and per-joint servo and brake status from the controller's report port 30002, which sends a status packet every 200 ms. It does not assume the arm is still in the mode it last set, so changes made outside Viam, such as from UFACTORY Studio, an emergency stop, or a controller fault, are picked up within one packet.

- Before a move, the arm is set up again unless the report shows it already in the right mode, with no error or warning, and every joint ready.
- After each mode change, the module waits up to 500 ms for the report to show the arm in the new mode and ready. If the controller reports an error instead, or the arm isn't ready by then, the call fails with the reported mode, state, and error.
- `ManualMode` returns the mode the controller reports, so it also reflects manual mode started from UFACTORY Studio or the button on the arm.

The arm fails to start if it can't connect to the report port. If the stream drops later, it reconnects in the background. Until it does, every move sets the arm up again, mode changes are not confirmed (a warning is logged), and `ManualMode` returns an error.

### DoCommand Reference

The following commands are available via `DoCommand` on the arm component.

#### Speed and Acceleration

**Go:**
```go
// Set speed (degrees/second)
xArmComponent.DoCommand(ctx, map[string]interface{}{"set_speed": 50.0})

// Set acceleration (degrees/second²)
xArmComponent.DoCommand(ctx, map[string]interface{}{"set_acceleration": 100.0})

// Set both
xArmComponent.DoCommand(ctx, map[string]interface{}{
    "set_speed":        50.0,
    "set_acceleration": 100.0,
})
```

**Python:**
```python
await arm.do_command({"set_speed": 50.0, "set_acceleration": 100.0})
```

#### Joint Torques

```go
resp, err := xArmComponent.DoCommand(ctx, map[string]interface{}{"load": ""})
// resp["load"] contains a []float64 of per-joint torque values
```

#### UFactory Gripper Control (via arm DoCommand)

> [!NOTE]
> `"setup_gripper": true` must be included in any gripper move command.

```go
// Open fully
xArmComponent.DoCommand(ctx, map[string]interface{}{
    "setup_gripper": true,
    "move_gripper":  850.0,
})

// Close
xArmComponent.DoCommand(ctx, map[string]interface{}{
    "setup_gripper": true,
    "move_gripper":  0.0,
})

// Get position (returns 0–850)
resp, _ := xArmComponent.DoCommand(ctx, map[string]interface{}{"get_gripper": true})
// resp["gripper_position"]

// Set speed (range 1–5000)
xArmComponent.DoCommand(ctx, map[string]interface{}{"set_gripper_speed": 2000.0})

// Get speed
resp, _ := xArmComponent.DoCommand(ctx, map[string]interface{}{"get_gripper_speed": true})
// resp["gripper_speed"]
```

#### Vacuum Gripper Control (via arm DoCommand)

```go
// Activate suction (grab)
xArmComponent.DoCommand(ctx, map[string]interface{}{"grab_vacuum": true})

// Release (open)
xArmComponent.DoCommand(ctx, map[string]interface{}{"open_vacuum": true})

// Get suction state
resp, _ := xArmComponent.DoCommand(ctx, map[string]interface{}{"get_vacuum_state": true})
// resp["vacuum_state"] is a bool
```

> [!NOTE]
> `grab_vacuum`, `open_vacuum`, and `get_vacuum_state` accept an optional `connection_type` (`"plugin"` or `"contact"`) alongside the command to select the vacuum gripper's wiring interface. When omitted, the arm auto-detects the interface from the arm model.

```go
// Override the auto-detected wiring interface
xArmComponent.DoCommand(ctx, map[string]interface{}{
    "grab_vacuum":     true,
    "connection_type": "contact",
})
```

#### Manual Mode (Teaching Mode)

Manual mode puts the arm into zero-gravity mode, allowing free movement by hand with gravity compensation active. Servos remain engaged — do not disable them.

```go
// Enter manual mode
xArmComponent.DoCommand(ctx, map[string]interface{}{"enter_manual_mode": true})

// Exit manual mode and return to normal operation
xArmComponent.DoCommand(ctx, map[string]interface{}{"exit_manual_mode": true})
```

> [!CAUTION]
> Ensure the arm's payload and mounting orientation are correctly configured in UFACTORY Studio before entering manual mode, or gravity compensation will be inaccurate and the arm may drift. See [Gripper payload defaults](#gripper-payload-defaults) for the payload the module assumes.

Entering manual mode fails if the controller doesn't reach it, and the error says why. Entering it while the arm touches something, such as the table or a fixture, typically raises controller error C37 (Abnormal Motion in Manual Mode): as the arm goes compliant, the contact moves it in a way the controller doesn't expect, so it stops the arm and leaves it stiff. Move the arm clear of the contact and enter manual mode again.

### Move Telemetry

Every move writes one JSON file to `telemetry_output_path`, named `<move_id>_<arm name>_realtime_trajectory.json` as the UR module's files are. Key names match the UR module's telemetry files where the data is the same. Samples cover each move from when it begins until it returns.

**Top level**

| Key | Type | Meaning |
|---|---|---|
| `move_id` | string | Random UUID chosen when the move begins; also in the file name |
| `timestamp` | string | Move start, RFC 3339 UTC |
| `end_timestamp` | string | When the move returned, RFC 3339 UTC |
| `robot_model` | string | e.g. `xArm6` |
| `resource_name` | string | The arm's name |
| `kind` | string | `unary`, `direct` or `streamed` |
| `planner` | string | What timed the steps: `raw`, `trajgen`, `none` (sent as given) or `caller` (streamed) |
| `configuration` | object, optional | `max_velocity_rad_per_sec` and `max_acceleration_rad_per_sec2`, one value per joint: the limits the move was planned with. Absent when the module applied no limits (streamed, `interpolate: false`) |
| `error` | string, optional | The error the move returned |
| `waypoints_rad` | `[][]float`, optional | The goals the caller asked for. Absent for streamed moves, where they are the same as `planned_trajectory` |
| `planned_trajectory` | array | Every step: `positions_rad` and `time_from_start_sec` |
| `sends` | array | One per step sent; see below |
| `realtime_samples` | array | One per 250 Hz packet from the controller's real-time port (30000, firmware 2.1.0 or later); see below |
| `realtime_drops` | int | Samples lost because the module fell behind, between the move's start and the file being written |

**`sends[]`**: times are µs since the move's start, on the host's monotonic clock. `sent_us − intended_us` is how late a send was.

| Key | Meaning |
|---|---|
| `step` | Index into `planned_trajectory` |
| `received_us` | Streamed only: when the step's batch came off the stream |
| `intended_us` | When the step was due |
| `sent_us` | When the send to the controller returned |

**`realtime_samples[]`**: joint arrays have one value per joint. A dropped connection or controller restart shows as a jump in `timestamp_us`.

| Key | Meaning |
|---|---|
| `timestamp_us` | Controller clock, µs |
| `host_recv_us` | When the host read the packet, µs since the move's start |
| `state`, `mode` | Controller state and motion mode |
| `cmd_num` | Commands queued in the controller |
| `positions_rad`, `velocities_rad_per_sec`, `accelerations_rad_per_sec2` | Measured joint motion |
| `target_positions_rad`, `target_velocities_rad_per_sec`, `target_accelerations_rad_per_sec2` | The controller's target; in servo mode, the last step sent |
| `actual_current`, `estimated_torque` | Per-joint current and torque, as the controller reports them |

A move only gets a file while the real-time port is sending samples. On a controller without the port, or when no sample has arrived for 2 seconds, moves run without telemetry.

### UFactory Studio Proxy

The arm hosts UFactory Studio at `http://<arm-ip>:18333`. When viam-server and the arm are on different subnets (e.g., direct Ethernet connection), Studio may not be reachable from your browser.

Enable `ufactory-studio-proxy` to start a local reverse proxy on the viam-server host:

```json
{
  "host": "192.168.1.2",
  "ufactory-studio-proxy": true,
  "ufactory-studio-proxy-port": 18333
}
```

Access Studio at `http://<viam-server-ip>:18333`. If port 18333 is in use, set `ufactory-studio-proxy-port` to a different value.

> [!CAUTION]
> The proxy listens on all interfaces with no authentication. Anyone who can reach that port has full access to UFactory Studio, which can command the arm to move, change settings, and update firmware. Only enable this on trusted networks, or restrict access with firewall rules.

## Gripper payload defaults

The TCP payload (the mass and center of gravity on the flange) is managed in UFACTORY Studio. The module never overwrites a payload set there; it only fills in a gripper preset when the controller has none.

The arm checks the controller's current TCP payload each time it enters manual mode through Viam, and on startup, after a controller reboot, after `Stop`, after leaving manual mode, and after a cleared error:

1. If the controller has a non-zero payload, it is kept as is. It may come from a UFACTORY Studio preset, payload identification, or the controller's saved settings.
2. Otherwise, the configured gripper's preset from the table below is sent. It isn't saved on the controller, so it lasts until the control box reboots, and the next check sends it again.

Each check logs the payload the arm assumes is on the end effector. It logs a warning when that payload is more than 0.05 kg away from the configured gripper's preset, or is non-zero with no UFACTORY gripper configured. If the logged payload doesn't match what is mounted (for example, the gripper holds tooling or a heavy part), set the correct payload in UFACTORY Studio. A wrong payload makes the arm drift or resist in manual mode.

The arm starts before its gripper, so on startup the gripper's preset isn't known yet and the arm applies it at the next of those checks, typically the first manual-mode entry. Manual mode started from UFACTORY Studio or the button on the arm doesn't go through Viam, so it uses whatever payload the controller already has.

The payload is read from the controller's report port 30002 (see [Arm State](#arm-state)). If that stream drops, the payload is left unchanged until it reconnects.

| Gripper model | Mass (kg) | Center of gravity (mm) | Source |
|---|---|---|---|
| `gripper` (G1) | 0.82 | (0, 0, 48) | UFACTORY Studio preset |
| `gripper` (G2) | 0.82 | (0, 0, 48) | G1 preset; UFACTORY publishes no G2 preset |
| `vacuum_gripper` | 0.61 | (0, 0, 53) | UFACTORY Studio preset |
| `gripper_lite` | 0.25 | (0, 0, 30) | UFACTORY URDF |
| `vacuum_gripper_lite` | 0.14 | (0, 0, 30) | UFACTORY URDF |

## Gripper

The standard two-finger gripper for xArm6/xArm7, in both the G1 and the current G2 (AG1200) generation.

The generation is detected at startup by probing for force control: the module reads the G2 control block at `0x0C00`, and a gripper that rejects it with a Modbus exception is a G1. Set `gripper_version` to skip detection entirely.

On a G2 the module uses the force block-write for `Grab`/`Open` and reads the gripper's own object-detected bit for `IsHoldingSomething`

`SetPercentOpen`, `GetPercentOpen` and `GetProperties` are supported on both generations (`percent_open_supported` is `true`). `0.0` is where `Grab` closes to and `1.0` is where `Open` opens to (raw position 840), and `SetPercentOpen` is a plain position move on both generations, at `gripper_speed`, so a newer target can take over mid-move. On a G2, `Open` and `Grab` still use the force-limited grasp (`gripper_force`), because every force block-write restarts the grasp and a stream of them would barely move the jaws. Each move blocks until the jaws settle, and any later move cancels it, so `SetPercentOpen` can be streamed at a fixed rate. `Stop` cancels the move in flight and holds the jaws where they are; the gripper has no stop command, so this commands the current position as the new target. `IsMoving` is `true` while a move is in flight and, on a G2, while the gripper reports motion.

```json
{
  "arm": "my-xarm",
  "gripper_speed": 2000,
  "gripper_force": 50
}
```

| Name | Type | Inclusion | Description |
|------|------|-----------|-------------|
| `arm` | string | **Required** | Name of the arm component this gripper is attached to. |
| `gripper_version` | string | Optional | `"g1"` or `"g2"`. Bypasses detection entirely. Omit to detect from firmware version. |
| `gripper_speed` | int | Optional | Default speed on startup (1–5000). G2 defaults to 2000; G1 is left on its firmware default (1500) when omitted. |
| `gripper_force` | int | Optional | G2 only. Grasp force as a percentage (1–100). Defaults to 50. Ignored on a G1, which has no force register. |
| `use_collision_meshes` | bool | Optional | When `true`, reports the collision mesh the module ships instead of the default hand-authored bounding boxes. `use_urdfs` still works as this with a warning. |
| `mesh_decimation_ratio` | float64 | Optional | With `use_collision_meshes`, the share of the mesh's triangles kept, `0.1` by default or at `0`. In `[0, 1]`, and `1` keeps every triangle. |

### DoCommand

> [!NOTE]
> `get` and `set` are deprecated and will be removed in a future release: use `GetPercentOpen` and `SetPercentOpen`. They keep working, run through the same code as those methods, and log a warning the first time either is used. Like `SetPercentOpen`, `set` is a plain position move on both generations. Every `get` and `set` response also carries a `deprecated` field with the same notice.

```go
// Get current position (0–850)
resp, _ := gripperComponent.DoCommand(ctx, map[string]interface{}{"get": true})
// resp["pos"]

// Move to a specific position (0–850)
resp, _ := gripperComponent.DoCommand(ctx, map[string]interface{}{"set": 500.0})
// resp["position"]

// Set/get gripper speed (proxied to arm DoCommand)
resp, err := gripperComponent.DoCommand(context.Background(), map[string]interface{}{"set_gripper_speed": 2000})
resp, err := gripperComponent.DoCommand(context.Background(), map[string]interface{}{"get_gripper_speed": true})

// G2 gripper only — set/get the grasp current/torque (0-100%). Affects how hard the gripper squeezes.
resp, err := gripperComponent.DoCommand(context.Background(), map[string]interface{}{"set_gripper_torque": 50})
resp, err := gripperComponent.DoCommand(context.Background(), map[string]interface{}{"get_gripper_torque": true})

// G2 gripper only — close to a position with a force limit
gripperComponent.DoCommand(context.Background(), map[string]interface{}{
    "grab_with_torque": map[string]interface{}{
        "position": 100,  // 0-850
        "speed":    3000, // 1-5000
        "torque":   100,  // 0-100%
    },
})
```

## Gripper Lite

Two-finger gripper for the Lite 6.

The gripper is binary: two digital outputs drive it fully open or closed, with no position control. `SetPercentOpen` below `0.5` does exactly what `Grab` does, and from `0.5` up exactly what `Open` does. `GetPercentOpen` returns the last commanded state (`0.0` closed, `1.0` open), not a measurement, since the gripper reports no jaw position; it returns an error before the first command and after `Stop`. A new `SetPercentOpen`, `Open` or `Grab` cancels the call in flight. `Stop` cancels it and drives both outputs low.

```json
{
  "arm": "my-xarm"
}
```

| Name | Type | Inclusion | Description |
|------|------|-----------|-------------|
| `arm` | string | **Required** | Name of the arm component this gripper is attached to. |
| `use_collision_meshes` | bool | Optional | When `true`, reports the collision mesh the module ships instead of the default hand-authored bounding boxes. `use_urdfs` still works as this with a warning. |
| `mesh_decimation_ratio` | float64 | Optional | With `use_collision_meshes`, the share of the mesh's triangles kept, `0.1` by default or at `0`. In `[0, 1]`, and `1` keeps every triangle. |

### DoCommand

```go
// Open
gripperLiteComponent.DoCommand(ctx, map[string]interface{}{"gripper_lite_action": "open"})

// Close
gripperLiteComponent.DoCommand(ctx, map[string]interface{}{"gripper_lite_action": "close"})

// Stop
gripperLiteComponent.DoCommand(ctx, map[string]interface{}{"gripper_lite_action": "stop"})

// Check if holding something
resp, _ := gripperLiteComponent.DoCommand(ctx, map[string]interface{}{"gripper_lite_action": "is_closed"})
// resp["gripper_lite_action"]["is_closed"] is a bool
```

## Vacuum Gripper

For use with the standard xArm vacuum gripper. Both wiring interfaces are supported: the older **plug-in** connection (arm drives TGPIO outputs 0/1) and the newer **contact** connection (TGPIO outputs 3/4). The interface is auto-detected from the arm model — xArm850 and xArm ≥1305 default to `contact`, other arms default to `plugin` — and can be overridden with `connection_type`.

The vacuum is binary (on or off), with no strength control. `SetPercentOpen` below `0.5` does exactly what `Grab` does, turning suction on and waiting for the seal, and from `0.5` up exactly what `Open` does, turning suction off. `GetPercentOpen` returns the last commanded state (`0.0` suction on, `1.0` off), not a measurement; it returns an error before the first command. A new `SetPercentOpen`, `Open` or `Grab` cancels the call in flight. `Stop` cancels it and leaves the suction as it is, so a held part is not dropped.

```json
{
  "arm": "my-xarm",
  "vacuum_length_mm": 48,
  "connection_type": "contact"
}
```

| Attribute | Type | Inclusion | Description |
|-----------|------|-----------|-------------|
| `arm` | string | **Required** | Name of the arm component this vacuum gripper is attached to. |
| `vacuum_length_mm` | number | Optional | Length of the vacuum gripper attachment, in millimeters. |
| `connection_type` | string | Optional | Vacuum wiring interface: `"plugin"` or `"contact"`. Empty (default) auto-detects from the arm model. Set this explicitly if you're running an older plug-in gripper on an xArm850 or xArm ≥1305, since those arms auto-detect as `contact`. |
| `vacuum_seal_timeout_ms` | int | Optional | How long `Grab` waits for the vacuum seal sensor before returning `false`. Default `100`. |
| `use_collision_meshes` | bool | Optional | When `true`, reports the collision mesh the module ships instead of the default hand-authored bounding box. `vacuum_length_mm` adds the suction tube either way. `use_urdfs` still works as this with a warning. |
| `mesh_decimation_ratio` | float64 | Optional | With `use_collision_meshes`, the share of the mesh's triangles kept, `0.1` by default or at `0`. In `[0, 1]`, and `1` keeps every triangle. |

## Vacuum Gripper Lite

Vacuum gripper for the Lite 6. This model always uses the plug-in connection and ignores `connection_type`. `SetPercentOpen`, `GetPercentOpen` and `Stop` behave as on `vacuum_gripper`.

```json
{
  "arm": "my-xarm",
  "vacuum_length_mm": 48
}
```

| Attribute | Type | Inclusion | Description |
|-----------|------|-----------|-------------|
| `arm` | string | **Required** | Name of the arm component this vacuum gripper is attached to. |
| `vacuum_length_mm` | number | Optional | Length of the vacuum gripper attachment, in millimeters. |
| `vacuum_seal_timeout_ms` | int | Optional | How long `Grab` waits for the vacuum seal sensor before returning `false`. Default `100`. |
| `use_collision_meshes` | bool | Optional | When `true`, reports the collision mesh the module ships instead of the default hand-authored bounding box. `vacuum_length_mm` adds the suction tube either way. `use_urdfs` still works as this with a warning. |
| `mesh_decimation_ratio` | float64 | Optional | With `use_collision_meshes`, the share of the mesh's triangles kept, `0.1` by default or at `0`. In `[0, 1]`, and `1` keeps every triangle. |

## Force Torque Sensor

Model `viam:ufactory:ft_sensor` exposes the UFactory wrist-mounted 6-axis
Force/Torque sensor as a Viam `sensor`. It depends on a configured xArm and reads
through the arm's controller connection. Requires controller firmware >= 1.8.3.

**Supported arms:** `xArm6`, `xArm7`, and `xArm850`. The `lite6` is not supported.

> **Prerequisite:** The sensor must be **commissioned in UFactory Studio before use**
> (Externals → Torque Sensor: confirm a real SN/firmware appear, then run payload
> identification / zeroing). The module enables the controller's data stream
> on-demand from `Readings` (it defaults off after a controller boot, which
> otherwise yields all-zero reads), but it does not run identification/zeroing —
> do that in Studio first, or reads will return meaningless values.

> **Overloaded sensor:** If reads are all-zero and the sensor's error register is
> non-zero (over-limit on any axis), the sensor has latched an overload fault. This
> can only be cleared by **power-cycling the controller**; no software command
> clears the sensor's own fault latch.

### Configuration

```json
{
  "arm": "my-xarm"
}
```

| Attribute | Type   | Required | Description |
|-----------|--------|----------|-------------|
| `arm`     | string | yes      | Name of the xArm this sensor is attached to. |

### Readings

`GetReadings` returns the six force/torque values keyed with their units:

```json
{ "Fx_N": -0.987, "Fy_N": -2.923, "Fz_N": -18.356,
  "TRx_Nm": -0.0012, "TRy_Nm": -0.0914, "TRz_Nm": 0.00698 }
```

Forces (`Fx_N`, `Fy_N`, `Fz_N`) are in newtons; torques (`TRx_Nm`, `TRy_Nm`,
`TRz_Nm`) are in newton-metres.

If a read comes back all-zero (the signature of a stream that was disabled by a
controller event), `Readings` attempts a one-shot re-enable and re-reads — so a
disabled stream self-heals without a reconfigure. If it's still all-zero after
that (disconnected, or an overload latch that only a power-cycle clears),
`Readings` returns an error instead of silently reporting zeros.

### DoCommand

| Command | Effect |
|---------|--------|
| `{"tare": true}` | Zero the sensor at the current reading. Hold the arm stationary at the unloaded reference pose first. |

## UFactory xArm Resources

- [UFactory xArm User Manual](https://www.ufactory.cc/wp-content/uploads/2023/05/xArm-User-Manual-V2.0.0.pdf)
- [UFactory xArm Developer Manual](https://www.ufactory.cc/wp-content/uploads/2023/04/xArm-Developer-Manual-V1.10.0.pdf)
- [UFactory xArm Gripper User Manual](http://download.ufactory.cc/xarm/tool/Gripper%20User%20Manual.pdf?v=1594857600061)
- [UFactory xArm Vacuum Gripper User Manual](https://static.generation-robots.com/media/xArm-Vacuum-Gripper-User-Manual-V1.6.1.pdf)
