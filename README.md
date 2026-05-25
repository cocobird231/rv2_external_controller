# rv2_external_controller

A ROS 2 package that bridges an external device (e.g. a joystick or gamepad on a remote machine) to the rv2 control stack via the **IDClient** TCP messaging layer and the **ControlSignalManager (CSM)** arbitration framework.

## Overview

```
Remote device                    rv2 robot
┌──────────────┐   TCP/JSON   ┌──────────────────────────────┐
│  ID Server + │─────────────►│  ExternalControllerNode      │
│  Joystick    │              │  (IDClient ↔ CSM bridge)     │
└──────────────┘              └──────────────┬───────────────┘
                                             │ ControlSignalSource<Joy>
                                             ▼
                                    ControlSignalManager
                                    (rv2 control server)
```

The node connects to a remote ID server using `IDClient`, receives multiplexed joystick data encoded as JSON, decodes them into `sensor_msgs/Joy` messages, and publishes those messages through a CSM channel so the rv2 control stack can arbitrate them alongside other control sources.

## Package Structure

```
rv2_external_controller/
├── config/
│   └── external_controller.yaml    # Default ROS 2 parameters
├── launch/
│   └── external_controller.launch.py
├── src/
│   ├── external_controller_node.cpp # Composable node implementation
│   ├── IDClient.h                   # IDClient library header
│   └── libIDClient.so               # Pre-built IDClient shared library
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Dependencies

### ROS 2 packages

| Package | Declared in | Role |
|---|---|---|
| `ament_cmake` | buildtool | CMake build system integration |
| `rclcpp` | `<depend>` | ROS 2 C++ client library |
| `rclcpp_components` | `<depend>` | Composable node / component container support |
| `sensor_msgs` | `<depend>` | `sensor_msgs/Joy` message type |
| `std_msgs` | `<depend>` | Standard ROS 2 message types |
| `rv2_interfaces` | `<depend>` | `ControlSignalManager`, `ControlSignalSource`, `ControlSignalConst` |
| `rv2_control_signal_transport` | `<depend>` | CSM transport layer |

### System / third-party libraries

| Library | Install | Role |
|---|---|---|
| `nlohmann-json3-dev` | `apt install nlohmann-json3-dev` | Header-only JSON library used to decode IDClient payloads |
| `libIDClient.so` | Bundled (`src/`) | Pre-built TCP client library for ID-server communication |

## Building

```bash
cd <ros2_ws>
colcon build --packages-select rv2_external_controller
source install/setup.bash
```

## Running

### With launch file (recommended)

```bash
ros2 launch rv2_external_controller external_controller.launch.py \
    external_host_ip:=<server_ip> \
    external_port:=<port> \
    external_id:=<device_id>
```

### Standalone node

```bash
ros2 run rv2_external_controller external_controller \
    --ros-args --params-file config/external_controller.yaml \
    -p external_host_ip:=<server_ip> \
    -p external_port:=<port> \
    -p external_id:=<device_id>
```

## Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `server_name` | string | `control_server` | Name of the target CSM server |
| `csm_name` | string | `external_controller` | Name of this node's ControlSignalManager |
| `channel_name` | string | `external_control` | CSM channel used to publish Joy signals |
| `priority` | int | `50` | Source priority for CSM arbitration (0–127) |
| `timeout_ms` | int | `1000` | Control signal timeout (ms) |
| `disconnect_timeout_ms` | int | `3000` | Disconnect detection timeout (ms) |
| `send_rate_ms` | int | `50` | Publish period (ms); 50 ms → 20 Hz |
| `csm_status_timer_interval_ms` | int | `1000` | CSM status reporting interval (ms) |
| `external_host_ip` | string | `""` | IP address or hostname of the IDClient server |
| `external_port` | string | `""` | TCP port of the IDClient server |
| `external_id` | string | `""` | Device ID used to register with the IDClient server |
| `external_timeout_ms` | int | `2000` | Remote signal inactivity timeout (ms) |
| `reconnect_ms` | int | `2000` | IDClient reconnect / heartbeat interval (ms) |

## Wire Protocol

The node expects JSON messages from the IDClient server in the following format:

```json
{
  "joys": [
    {
      "frame_id": "joystick_0",
      "axes_offset": 0,
      "axes_length": 6,
      "buttons_offset": 0,
      "buttons_length": 12
    }
  ],
  "axes":    [0.0, 0.0, 1.0, 0.0, 0.0, -1.0],
  "buttons": [0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0]
}
```

Multiple joystick entries can share a single `axes` / `buttons` array using offset and length fields. Each entry becomes an independent `sensor_msgs/Joy` message identified by `frame_id`.

## Node Behaviour

1. **Startup** — parameters are declared and read; the CSM is created. A 500 ms one-shot timer defers service-dependent initialisation until the executor is spinning.
2. **Registration** — the node registers a `Joy` ControlSignalSource with the CSM server identified by `server_name`.
3. **IDClient connection** — a background thread connects to the ID server and re-attempts on failure every `reconnect_ms` milliseconds.
4. **Receive** — incoming JSON frames are parsed and stored in a per-`frame_id` map.
5. **Publish** — a wall timer fires every `send_rate_ms` milliseconds and round-robins through the joystick map, forwarding new entries via the CSM source.
6. **Timeout** — if no message is received within `external_timeout_ms` milliseconds the joystick map is cleared to prevent stale commands.
7. **Shutdown** — the IDClient thread and receive thread are joined before the node is destroyed.
