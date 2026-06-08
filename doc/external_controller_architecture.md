# ExternalControllerNode — Architecture & API Manual

## 1. System Overview

`ExternalControllerNode` is a ROS 2 composable node that acts as a transparent
bridge between a remote IDClient TCP server and the rv2 control stack.  It
receives multiplexed joystick data over a persistent TCP connection, decodes
each logical joystick device from a shared JSON frame, and publishes individual
`sensor_msgs/Joy` messages through a **ControlSignalManager (CSM)** source
channel.

### System architecture diagram

```mermaid
graph TB
    subgraph Remote["Remote Side (IDServer host)"]
        JOYS["Joystick devices"]
        MUX["Joystick multiplexer<br/>(JSON encoder)"]
        SRV["IDServer<br/>TCP listener"]
        JOYS --> MUX --> SRV
    end

    subgraph Node["ExternalControllerNode (rv2 robot)"]
        IDCT["IDClient<br/>(TCP client)"]
        RECV["_onRecvMsg()<br/>receive thread"]
        DEC["_decodeAndStore()<br/>JSON → JoyEntry map"]
        MAP["joyMap_<br/>{frame_id → JoyEntry}"]
        TIMER["sendTimer_<br/>(wall timer)"]
        CSM_S["ControlSignalManager<br/>(Source CSM)"]
        SRC["ControlSignalSource&lt;Joy&gt;<br/>(Publisher)"]

        IDCT -->|"raw JSON string"| RECV
        RECV --> DEC
        DEC -->|"swStateMtx_"| MAP
        TIMER -->|"round-robin pick"| MAP
        TIMER --> CSM_S
        CSM_S --> SRC
    end

    subgraph Server["rv2 Server (ControlServerNode)"]
        CSM_R["ControlSignalManager<br/>(Server CSM)"]
        SINK["ControlSignalSink&lt;Joy&gt;<br/>(Subscription)"]
        CTRL["ControlServer<br/>(arbitration + output)"]

        CSM_R --> SINK --> CTRL
    end

    SRV -->|"TCP frames"| IDCT
    SRC -->|"channel_name topic"| SINK

    Node -->|"control_signal_reg service<br/>(registration)"| Server
```

### Registration sequence

```mermaid
sequenceDiagram
    participant Exec as ROS executor
    participant IT as initTimer_ (500 ms)
    participant ITH as initThread_
    participant CSM_S as Source CSM
    participant CSM_R as Server CSM (remote)

    Exec->>IT: timer fires
    IT->>IT: cancel self
    IT->>ITH: std::thread(_init)
    ITH->>CSM_S: registerSource(info, 5000 ms)
    CSM_S->>CSM_R: control_signal_reg (service call)
    CSM_R-->>CSM_S: SRV_RES_SUCCESS
    CSM_S->>CSM_S: create ControlSignalSource<Joy>
    CSM_S-->>ITH: return true
    ITH->>Exec: create_wall_timer(sendTimer_)
    ITH->>ITH: launch idclientThread_
```

---

## 2. UML Class Diagram

```mermaid
classDiagram
    direction TB

    class JoyEntry {
        +msg : sensor_msgs::msg::Joy
        +is_new : bool
    }

    class ExternalControllerNode {
        <<composable node>>
        -serverName_ : string
        -csmName_ : string
        -channelName_ : string
        -priority_ : int8_t
        -timeoutNs_ : int64_t
        -disconnectNs_ : int64_t
        -sendRateMs_ : int64_t
        -sendFreqHz_ : float
        -extHost_ : string
        -extPort_ : string
        -extID_ : string
        -extTimeoutMs_ : int64_t
        -reconnectMs_ : int64_t
        -csm_ : unique_ptr ControlSignalManager
        -idclientMtx_ : mutex
        -idclient_ : unique_ptr IDClient
        -idclientReady_ : atomic bool
        -swStateMtx_ : mutex
        -joyMap_ : map string JoyEntry
        -nextJoyKey_ : string
        -lastRecvTs_ : time_point
        -sendTimer_ : TimerBase
        -initTimer_ : TimerBase
        -initThread_ : thread
        -idclientThread_ : thread
        -exitF_ : atomic bool
        +ExternalControllerNode(options)
        +~ExternalControllerNode()
        -_init()
        -_registerSource(channel, type) bool
        -_idclientThreadFn()
        -_connectIDClient()
        -_heartbeatIDClient()
        -_destroyIDClient()
        -_onRecvMsg(idc, from, msg)
        -_decodeAndStore(idc, from, msg)
        -_sendTimerCb()
    }

    class ControlSignalManager {
        +registerSource(info, timeoutMs) bool
        +getSource(channelName) BaseControlSignalSource
        +getSourceState(channelName) ControlSignalState
        +getName() string
    }

    class BaseControlSignalSource {
        <<abstract>>
        +sendErased(msg, cmdSuccess) bool
        +getState() ControlSignalState
        +getInfo() ControlSignalInfo
        +markDisconnected()
    }

    class IDClient {
        +connToServer()
        +regToServer(id)
        +requestIDTableFromServer()
        +isServerConn() bool
        +setRecvMsgEventHandler(cb, flag)
    }

    ExternalControllerNode --|> rclcpp_Node : inherits
    ExternalControllerNode "1" *-- "1" ControlSignalManager : csm_
    ExternalControllerNode "1" *-- "0..1" IDClient : idclient_
    ExternalControllerNode "1" *-- "0..*" JoyEntry : joyMap_
    ControlSignalManager "1" o-- "0..1" BaseControlSignalSource : sources_
```

---

## 3. Threading Model

```mermaid
graph LR
    subgraph ExecutorThreadPool["ROS 2 MultiThreadedExecutor"]
        IT["initTimer_ callback<br/>(fires once at +500 ms)"]
        ST["sendTimer_ callback<br/>(fires every send_rate_ms)"]
        SVC["service response callbacks<br/>(registerSource reply)"]
    end

    subgraph InitThread["initThread_"]
        INIT["_init()<br/>→ registerSource() [blocking]<br/>→ create_wall_timer()<br/>→ launch idclientThread_"]
    end

    subgraph IDCThread["idclientThread_"]
        LOOP["loop until exitF_:<br/>_connectIDClient() or<br/>_heartbeatIDClient()<br/>sleep(100 ms chunks)"]
    end

    subgraph IDCRecvThread["IDClient internal receive thread"]
        RECV["_onRecvMsg()<br/>→ _decodeAndStore()<br/>(writes swStateMtx_)"]
    end

    IT -->|"launches"| InitThread
    InitThread -->|"launches"| IDCThread
    IDCThread -->|"creates IDClient"| IDCRecvThread
    ST -->|"reads swStateMtx_<br/>calls sendErased()"| ExecutorThreadPool
```

### Mutex ownership

| Mutex | Protects | Writers | Readers |
|---|---|---|---|
| `idclientMtx_` | `idclient_`, `idclientReady_` | `idclientThread_` | `idclientThread_`, destructor |
| `swStateMtx_` | `joyMap_`, `nextJoyKey_`, `lastRecvTs_` | IDClient receive thread | `sendTimer_` callback |

---

## 4. IDClient Lifecycle State Machine

```mermaid
stateDiagram-v2
    [*] --> DISCONNECTED : initial (idclientReady_ = false)

    DISCONNECTED --> CONNECTING : _connectIDClient()
    CONNECTING --> CONNECTED : isServerConn() == true
    CONNECTING --> DISCONNECTED : exception or connection refused

    CONNECTED --> HEARTBEAT : each idclientThread_ cycle
    HEARTBEAT --> CONNECTED : requestIDTableFromServer() OK
    HEARTBEAT --> DISCONNECTED : IDClientException or exception\n→ _destroyIDClient()

    CONNECTED --> DISCONNECTED : exitF_ set (destructor)
    DISCONNECTED --> [*] : exitF_ set (destructor)

    note right of CONNECTED
        idclientReady_ = true
        IDClient receive thread active
        _onRecvMsg / _decodeAndStore running
    end note
```

---

## 5. Data Flow — Receive Path

```mermaid
flowchart TD
    TCP["TCP frame arrives at IDServer"]
    IDREC["IDClient internal receive thread<br/>calls _onRecvMsg()"]
    CHK1{exitF_ set?}
    CHK2{msg.empty()?}
    PARSE["nlohmann::json::parse(msg)"]
    PERR["RCLCPP_WARN (parse error)\nreturn"]
    LOOP["for each entry in 'joys' array"]
    BUILD["Build sensor_msgs::Joy\nfrom axes/buttons slice"]
    STORE["joyMap_[frame_id] = {msg, is_new=true}\nlastRecvTs_ = now()"]
    DERR["RCLCPP_WARN (decode error)\nreturn"]

    TCP --> IDREC --> CHK1
    CHK1 -->|yes| DONE1([return])
    CHK1 -->|no| CHK2
    CHK2 -->|yes| DONE2([return])
    CHK2 -->|no| PARSE
    PARSE -->|exception| PERR
    PARSE -->|ok| LOOP
    LOOP --> BUILD --> STORE
    STORE --> LOOP
    LOOP -->|done| DONE3([update lastRecvTs_ and return])
    BUILD -->|missing key exception| DERR
```

---

## 6. Data Flow — Send Path (sendTimerCb)

```mermaid
flowchart TD
    TICK["sendTimer_ fires (every send_rate_ms ms)"]
    TOUT{joyMap_ non-empty AND\nnow - lastRecvTs_ > extTimeoutMs_?}
    CLEAR["RCLCPP_WARN\njoyMap_.clear()\nnextJoyKey_.clear()"]
    GET["csm_->getSource(channelName_)"]
    NOBASE{base == nullptr?}
    EMPTY{joyMap_.empty()?}
    CURSOR["Locate cursor at nextJoyKey_\n(fallback to begin())"]
    WALK["Walk round-robin\nlooking for is_new == true"]
    FOUND{Found new entry?}
    PUBLISH["base->sendErased(&joy, cmdOk)"]
    SKIP([return — skip tick])
    ADV["Advance nextJoyKey_ to next key\nSet entry.is_new = false"]

    TICK --> TOUT
    TOUT -->|yes| CLEAR --> GET
    TOUT -->|no| GET
    GET --> NOBASE
    NOBASE -->|yes| SKIP
    NOBASE -->|no| EMPTY
    EMPTY -->|yes| SKIP
    EMPTY -->|no| CURSOR --> WALK --> FOUND
    FOUND -->|no| SKIP
    FOUND -->|yes| ADV --> PUBLISH
```

---

## 7. API Reference

### `ExternalControllerNode`

**Plugin name:** `ExternalControllerNode`  
**Base class:** `rclcpp::Node`  
**Header:** `src/external_controller_node.cpp` (composable node; no public header)

#### Constructor

```cpp
explicit ExternalControllerNode(const rclcpp::NodeOptions& options);
```

Declares and reads all ROS 2 parameters, creates the `ControlSignalManager`
(which advertises `csm_name/control_signal_reg` and
`csm_name/control_signal_info_req` service servers immediately), logs all
parameter values, and schedules a 500 ms one-shot timer to launch the deferred
init thread.

No blocking calls are made in the constructor.

#### Destructor

```cpp
~ExternalControllerNode();
```

Sets `exitF_` to stop all threads, then joins them in this order:

1. `idclientThread_` — waits for the current connect/heartbeat cycle to finish.
2. IDClient destructor (via `_destroyIDClient()`) — joins the internal receive thread.
3. `initThread_` — waits for any in-progress registration to complete.

#### Private methods

| Method | Thread | Description |
|---|---|---|
| `_init()` | `initThread_` | Registers the Joy source, creates `sendTimer_`, launches `idclientThread_`. |
| `_registerSource(channel, type)` | `initThread_` | Builds `ControlSignalInfo` and calls `csm_->registerSource()`. Returns `true` on success. |
| `_idclientThreadFn()` | `idclientThread_` | Main loop: calls `_connectIDClient()` or `_heartbeatIDClient()` each cycle, sleeps in 100 ms chunks. |
| `_connectIDClient()` | `idclientThread_` | Creates an `IDClient`, registers the receive callback, connects and registers with the server. |
| `_heartbeatIDClient()` | `idclientThread_` | Sends a keep-alive `requestIDTableFromServer()` call; destroys the client on any exception. |
| `_destroyIDClient()` | any | Moves `idclient_` out under the lock, resets `idclientReady_`, then destroys the client outside the lock. |
| `_onRecvMsg(idc, from, msg)` | IDClient receive thread | Guards against shutdown and empty messages; forwards to `_decodeAndStore()`. |
| `_decodeAndStore(idc, from, msg)` | IDClient receive thread | Parses JSON, slices axes/buttons for each `"joys"` entry, stores results in `joyMap_`. |
| `_sendTimerCb()` | ROS executor | Enforces remote timeout; round-robins `joyMap_` and calls `base->sendErased()`. |

---

### `JoyEntry`

```cpp
struct JoyEntry {
    sensor_msgs::msg::Joy msg;   // Latest decoded Joy message.
    bool is_new = false;         // True when msg was updated but not yet published.
};
```

Internal buffer entry stored in `joyMap_`, keyed by `frame_id`. Acts as a
single-producer / single-consumer flag: set by the IDClient receive thread,
cleared by `_sendTimerCb()` after the message has been published.

---

## 8. Configuration Reference

### `config/external_controller.yaml`

```yaml
external_controller:
  ros__parameters:
    # ── CSM / source registration ─────────────────────────────────────────────
    server_name:                  control_server   # target CSM name
    csm_name:                     external_controller
    channel_name:                 external_control
    priority:                     50               # 0–127; higher = preferred
    timeout_ms:                   1000             # TIMEOUT after 1 s silence
    disconnect_timeout_ms:        3000             # auto-remove after 3 s in TIMEOUT
    send_rate_ms:                 50               # 20 Hz publish rate
    csm_status_timer_interval_ms: 1000

    # ── IDClient TCP connection ───────────────────────────────────────────────
    external_host_ip:   ""          # set at launch time
    external_port:      ""          # set at launch time
    external_id:        ""          # set at launch time
    external_timeout_ms: 2000       # clears joyMap_ if no data for 2 s
    reconnect_ms:        2000       # retry connection every 2 s
```

### `launch/external_controller.launch.py` — launch arguments

| Argument | Default | Description |
|---|---|---|
| `config_file` | `config/external_controller.yaml` in package | Full path to parameter YAML |
| `external_host_ip` | `""` | Override host IP (non-empty values override the YAML) |
| `external_port` | `""` | Override TCP port |
| `external_id` | `""` | Override device ID |

---

## 9. Hosted ROS 2 Services

The `ControlSignalManager` inside `ExternalControllerNode` advertises two
services under the prefix `<csm_name>/`:

| Service | Type | Description |
|---|---|---|
| `<csm_name>/control_signal_reg` | `rv2_interfaces/srv/ControlSignalReg` | Accepts Source registrations from other CSMs; creates matching Sinks. |
| `<csm_name>/control_signal_info_req` | `rv2_interfaces/srv/ControlSignalInfoReq` | Returns the `ControlSignalInfo` list for all managed Sources and Sinks. |

With default parameters, these are:

- `external_controller/control_signal_reg`
- `external_controller/control_signal_info_req`
