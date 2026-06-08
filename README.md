# rv2_external_controller

ROS 2 composable node that bridges an **IDClient TCP connection** to the rv2
control stack as an external joystick (Joy) source.

The node connects to a remote ID server over TCP, receives multiplexed joystick
data encoded as a JSON payload, decodes individual `sensor_msgs/Joy` messages,
and publishes them through a **ControlSignalManager (CSM)** channel so the rv2
arbitration layer can treat them alongside other control sources.

---

## Package contents

| Path | Description |
|---|---|
| `src/external_controller_node.cpp` | `ExternalControllerNode` composable node — full implementation |
| `src/IDClient.h` / `src/libIDClient.so` | Pre-built IDClient TCP library (bundled) |
| `config/external_controller.yaml` | Default ROS 2 parameter file |
| `launch/external_controller.launch.py` | Launch file (multi-threaded container) |

---

## Architecture

```
┌──────────────────────────────────────────────────────────────────┐
│  Remote side (e.g. joystick multiplexer / teleoperation host)    │
│                                                                  │
│  IDServer ──── TCP ────► IDClient (inside ExternalControllerNode)│
│              JSON payload                                         │
└──────────────────────────────────────────────────────────────────┘
                    │  _onRecvMsg → _decodeAndStore
                    ▼
┌──────────────────────────────────────────────────────────────────┐
│  ExternalControllerNode                                          │
│                                                                  │
│  joyMap_ {frame_id → JoyEntry}  ←── IDClient receive thread     │
│  ─────────────────────────────────────────────────────────────   │
│  sendTimer_ (round-robin) ──► ControlSignalManager              │
│                               └── ControlSignalSource<Joy>       │
│                                   └── Publisher<Joy>             │
└──────────────────────────────────────────────────────────────────┘
                    │  /channel_name  (ROS 2 topic)
                    ▼
┌──────────────────────────────────────────────────────────────────┐
│  rv2 server (e.g. ControlServerNode)                             │
│                                                                  │
│  ControlSignalManager (Server CSM)                               │
│  └── ControlSignalSink<Joy>  ◄──── topic subscription           │
│                                                                  │
│  ControlServer                                                   │
│  └── active-sink selection + output callbacks                    │
└──────────────────────────────────────────────────────────────────┘
```

Registration flow:
1. `ExternalControllerNode` calls `<server_name>/control_signal_reg` (service).
2. Server CSM creates a matching `ControlSignalSink<Joy>` and starts monitoring.
3. Local CSM stores a `ControlSignalSource<Joy>` (publisher) and begins sending.

---

## JSON wire format

Each TCP frame from the remote IDClient server must contain a UTF-8 JSON object:

```json
{
  "joys": [
    {
      "frame_id":       "joy0",
      "axes_offset":    0,
      "axes_length":    4,
      "buttons_offset": 0,
      "buttons_length": 8
    }
  ],
  "axes":    [0.0, 0.5, -0.3, 0.0],
  "buttons": [0, 1, 0, 0, 0, 0, 0, 0]
}
```

Multiple joystick descriptors may appear in `"joys"`. Each one slices its own
view into the shared `"axes"` / `"buttons"` flat arrays using `offset + length`
fields. All decoded joystick devices are stored in `joyMap_` keyed by
`frame_id` and published round-robin at `send_rate_ms` intervals.

---

## ExternalControllerNode

Composable node plugin: **`ExternalControllerNode`**

### Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `server_name` | string | `"control_server"` | Name of the target CSM (ControlServerNode) |
| `csm_name` | string | `"external_controller"` | This node's own CSM name |
| `channel_name` | string | `"external_control"` | CSM channel / ROS topic name for Joy signals |
| `priority` | int64 | `50` | Source priority for CSM arbitration (0–127) |
| `timeout_ms` | int64 | `1000` | Control signal inactivity timeout (ms) |
| `disconnect_timeout_ms` | int64 | `3000` | ms in TIMEOUT before CSM auto-removes the source (0 = never) |
| `send_rate_ms` | int64 | `50` | Joy publish interval in milliseconds |
| `csm_status_timer_interval_ms` | int64 | `1000` | CSM status / disconnect timer period (ms) |
| `external_host_ip` | string | `""` | IDClient server hostname or IP address |
| `external_port` | string | `""` | IDClient server TCP port |
| `external_id` | string | `""` | Device ID used to register with the IDClient server |
| `external_timeout_ms` | int64 | `2000` | Remote signal inactivity timeout (ms); clears `joyMap_` |
| `reconnect_ms` | int64 | `2000` | IDClient reconnect / heartbeat interval (ms) |

### Threading model

| Thread | Responsibility |
|---|---|
| ROS executor (multi-threaded) | Handles service calls, timer callbacks (`sendTimer_`, `initTimer_`) |
| `initThread_` | Runs `_init()`: blocks on `registerSource()` service call |
| `idclientThread_` | Manages IDClient lifecycle (connect → heartbeat → reconnect loop) |
| IDClient receive thread (internal) | Calls `_onRecvMsg` → `_decodeAndStore` on each incoming frame |

> **Requires `component_container_mt`** (multi-threaded executor) because
> `ControlSignalManager::registerSource()` blocks waiting for a service
> response while the executor must concurrently dispatch the reply callback.

---

## Usage

### Quickstart

```bash
ros2 launch rv2_external_controller external_controller.launch.py \
    external_host_ip:=192.168.1.100 \
    external_port:=8080 \
    external_id:=ctrl0
```

### Custom config file

```bash
ros2 launch rv2_external_controller external_controller.launch.py \
    config_file:=/path/to/my_external_controller.yaml
```

### Building

```bash
cd ~/ros2_ws
colcon build --packages-select rv2_external_controller
source install/setup.bash
```

---

## Dependencies

- `rclcpp`, `rclcpp_components`
- `sensor_msgs`, `std_msgs`
- `rv2_interfaces`
- `rv2_control_signal_transport`
- `nlohmann_json` (header-only, bundled with most ROS 2 distros)
- `libIDClient.so` (pre-built, bundled in `src/`)
