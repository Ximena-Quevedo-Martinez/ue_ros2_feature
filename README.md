<p align="center">
  <h1 align="center">ue_ros2_feature</h1>
  <p align="center">
    ROS 2 interface plugin for <a href="https://github.com/DLR-TS/gemstar">GEMSTAR</a><br/>
    <em>Publishes OSI sensor data as ROS 2 topics</em>
  </p>
</p>

---

## Overview

This plugin is a **consumer** in GEMSTAR's dataflow system (same role as `ue_logger_feature`). It receives sensor data via callbacks and publishes it as ROS 2 topics using serialized [ASAM OSI](https://www.asam.net/standards/detail/osi/) protobuf messages.

```mermaid
flowchart TD
    sensors["fa:fa-video GEMSTAR sensors
    camera, lidar"]
    manager["fa:fa-server ROS2Manager
    ISensorDataUpdate"]
    proto["fa:fa-compress protobuf
    SerializeAsString"]
    rcl["fa:fa-plug rcl_publish
    rcl C API"]
    dds["fa:fa-wifi DDS
    Fast-RTPS"]
    topics["fa:fa-broadcast-tower ROS 2 Topics
    /gemstar/sensor_view/..."]
    sub["fa:fa-desktop Subscribers
    ADORe  |  rosbag  |  RViz"]

    sensors -->|ISensorDataUpdate| manager
    manager --> proto
    proto --> rcl
    rcl --> dds
    dds --> topics
    topics --> sub

    style sensors fill:#4a90d9,stroke:#2c5f8a,color:#fff
    style manager fill:#5ba55b,stroke:#3d7a3d,color:#fff
    style proto fill:#d4a44c,stroke:#a67c30,color:#fff
    style rcl fill:#c0392b,stroke:#962d22,color:#fff
    style dds fill:#8e44ad,stroke:#6c3483,color:#fff
    style topics fill:#2c3e50,stroke:#1a252f,color:#fff
    style sub fill:#1abc9c,stroke:#148f77,color:#fff
```

Any ROS 2 subscriber can deserialize the messages using the OSI Python or C++ bindings.

## Topics

| Topic | Message Type | Content | Direction |
|:------|:------------|:--------|:---------:|
| `/gemstar/sensor_view/<id>` | `UInt8MultiArray` | `osi3::SensorView` serialized | `OUT` |
| `/gemstar/sensor_data/<id>` | `UInt8MultiArray` | `osi3::SensorData` serialized | `OUT` |
| `/gemstar/vehicle` | `UInt8MultiArray` | `osi3::BaseMoving` serialized | `OUT` |
| `/gemstar/traffic_lights` | `UInt8MultiArray` | _(Phase 2)_ | `OUT` |

## Requirements

| Dependency | Version | Install |
|:-----------|:--------|:--------|
| Linux | Ubuntu 22.04+ | - |
| Unreal Engine | 5.3 | [unrealengine.com](https://www.unrealengine.com) |
| ROS 2 | Humble | `sudo apt install ros-humble-desktop` |
| GEMSTAR | - | [DLR-TS/gemstar](https://github.com/DLR-TS/gemstar) |

## Setup

### 1. Copy ROS 2 libraries

```bash
./setup_thirdparty.sh
```

> Copies ~32 `.so` files and ~12 header packages from `/opt/ros/humble/` into `ThirdParty/ros2/`.
> These files are `.gitignore`d — each developer runs this script once.

### 2. Create the GameFeatureData asset

UE5 Game Feature plugins require a `.uasset` that **can only be created in the UE Editor**:

<details>
<summary><b>Step-by-step instructions (click to expand)</b></summary>

1. Launch the UE Editor with the GEMSTAR project
2. In **Content Browser** settings (gear icon), enable **Show Plugin Content**
3. Navigate to `/ue_ros2_feature/`
4. Right-click in empty space &rarr; **Miscellaneous &rarr; Data Asset**
5. Select class: **GameFeatureData**
6. Name it **`ue_ros2_feature`**
7. Double-click to open &rarr; **Actions** &rarr; **+** &rarr; **Game Feature Action - Add Components**
8. Set the component entry:
   - **Component Class**: `GEMSTAR_ROS2_Loader`
   - **Actor Class**: `GEMSTARRoot`

   > **Warning:** Without setting Actor Class, save will fail with _"Null ActorClass"_

9. **Ctrl+Shift+S** to Save All
10. **Restart the editor** — the plugin only picks up the new asset on startup

</details>

If the asset already exists (e.g. cloned from this repo), skip this step.

### 3. Configure

Add a `[ros2]` section to your map's GEMSTAR ini file:

```ini
[ros2]
Input=[lidar:sensor1, camera:sensor1]
NodeName=gemstar
Namespace=/gemstar
```

### 4. Build and verify

```bash
# Build
~/UE-5.3/Engine/Build/BatchFiles/Linux/Build.sh \
    GEMSTAREditor Linux Development path/to/GEMSTAR.uproject

# Launch editor, open a map with GEMSTARRoot, press Play

# Verify in another terminal:
source /opt/ros/humble/setup.bash
ros2 topic list                              # /gemstar/* topics
ros2 topic hz /gemstar/sensor_view/sensor_0  # ~60 Hz
```

## Architecture

Uses the **rcl C API** (not rclcpp) to avoid ABI conflicts between UE's clang/libc++ and ROS 2's gcc/libstdc++. The `extern "C"` boundary acts as an ABI firewall — same principle as the [sumo_c_wrapper](https://github.com/Ximena-Quevedo-Martinez/ue_sumo_feature).

```mermaid
graph LR
    subgraph ue["UE5 process &lpar;clang / libc++&rpar;"]
        direction LR
        Loader["GEMSTAR_ROS2_Loader
        UActorComponent"]
        Manager["ROS2Manager
        AActor, IGEMSTARManager"]
        Node["ROS2Node
        FROS2Node wrapper"]
    end

    subgraph boundary["extern C boundary"]
        rcl["rcl C API
        librcl.so"]
    end

    subgraph ros["ROS 2 middleware"]
        DDS["Fast-RTPS / DDS"]
    end

    Loader -->|spawns| Manager
    Manager -->|"Publish(bytes)"| Node
    Node -->|"rcl_publish()"| rcl
    rcl --> DDS

    style ue fill:#2c3e50,stroke:#1a252f,color:#ecf0f1
    style boundary fill:#c0392b,stroke:#962d22,color:#ecf0f1
    style ros fill:#8e44ad,stroke:#6c3483,color:#ecf0f1
    style Loader fill:#3498db,stroke:#2980b9,color:#fff
    style Manager fill:#27ae60,stroke:#1e8449,color:#fff
    style Node fill:#f39c12,stroke:#d68910,color:#fff
    style rcl fill:#e74c3c,stroke:#c0392b,color:#fff
    style DDS fill:#9b59b6,stroke:#7d3c98,color:#fff
```

| File | Role |
|:-----|:-----|
| `ROS2Node.h/cpp` | RAII wrapper around rcl (context, node, publishers) |
| `ROS2Manager.h/cpp` | GEMSTAR manager actor (ISensorDataUpdate consumer) |
| `GEMSTAR_ROS2_Loader.h/cpp` | Component that spawns ROS2Manager on GEMSTARRoot |