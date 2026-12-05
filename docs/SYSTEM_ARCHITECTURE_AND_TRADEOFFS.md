# 6-DOF Agricultural Robotic Arm: System Architecture & Architectural Trade-offs

**Project:** 6-DOF Robotic Arm with Gripper (6 Servos) for Agricultural Pick-and-Place (Ripe Tomato / Pepper Harvesting)  
**Target Software Stack:** Ubuntu 24.04 LTS, ROS 2 Jazzy Jalisco, Gazebo Harmonic (gz sim), MoveIt 2, `ros2_control`  
**Target Hardware Stack:** ESP32-S3 Handheld Controller, ESP32-S3-CAM Robot Unit, PCA9685 12-bit PWM Driver, 2S 18650 Li-ion Pack (with 2S BMS & USB-C Boost Charger), Dedicated 6 V (Servo) and 5 V (Logic) Buck Regulators  
**Project Timeline:** 2 Weeks (Agile Sprint)  
**File Location:** `docs/SYSTEM_ARCHITECTURE_AND_TRADEOFFS.md`

---

## 1. Executive Summary & Architectural Scope

The objective is to design, simulate, and build a low-cost 6-DOF agricultural harvesting arm capable of dual-mode operation:
1. **Manual Teleoperation (Standalone):** Handheld ESP32-S3 controller reading 4 analog joystick axes (on ADC1 pins) and 2 buttons, transmitting joint velocity/angle commands over **ESP-NOW** directly to an ESP32-S3-CAM robot unit driving 6 hobby servos via a PCA9685 I2C driver.
2. **Autonomous Harvesting (Laptop-in-the-Loop):** Laptop running ROS 2 Jazzy and MoveIt 2 connecting wirelessly to the robot unit's internal Wi-Fi Access Point (Channel 1). The laptop receives an HTTP MJPEG video stream from the fixed-mast camera, runs fruit detection (HSV ripeness filter + tabletop pose estimation), plans collision-free trajectories, and streams joint position commands to the arm in real time.

---

## 2. Architectural Comparison: PC-Side `ros2_control` over UDP vs. micro-ROS on ESP32-S3

To interface the ROS 2 software stack on the PC with the robot's physical microcontroller, two architectural strategies were evaluated:

### Option 1: PC-Side `ros2_control` Hardware Interface over UDP
- **Description:** A custom C++ `hardware_interface::SystemInterface` plugin runs within the PC's `controller_manager`. During `read()`, it receives non-blocking UDP telemetry packets from the robot; during `write()`, it serializes target joint positions into a compact 24-byte binary packet transmitted via POSIX UDP sockets to the ESP32-S3-CAM's static IP (`192.168.4.1:8888`). The ESP32 runs a lightweight FreeRTOS socket task on Core 1 that parses packets and updates the PCA9685 driver.
- **Official Reference:** [ros2_control Hardware Interface Documentation](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/writing_new_hardware_interface.html)

### Option 2: micro-ROS Client Directly on the ESP32-S3
- **Description:** The ESP32-S3-CAM runs the eProsima Micro XRCE-DDS client stack (via ESP-IDF or Arduino micro-ROS component), connecting to a `micro_ros_agent` process on the PC. The ESP32 becomes a native ROS 2 entity that directly creates publishers (`/joint_states`) and action/trajectory subscribers.
- **Official Reference:** [micro-ROS Hardware Guidelines & Architecture](https://micro.ros.org/docs/overview/hardware/)

---

## 3. Weighted Decision Matrix

Weights are structured around the reality of a **2-week sprint** conducted by a team **new to ROS 2**, where hardware bring-up and software simulation must advance in parallel without blocker bugs.

| Evaluation Criterion | Weight | Option 1: PC `ros2_control` + UDP | Option 2: micro-ROS on ESP32-S3 | Technical Rationale & Trade-off |
| :--- | :---: | :---: | :---: | :--- |
| **Risk of Project Failure** | **30%** | **9 / 10** | **3 / 10** | **Memory & Peripheral Contention:** The ESP32-S3-CAM must simultaneously manage camera DMA buffers (OV2640), JPEG hardware encoding, Wi-Fi SoftAP, and PCA9685 I2C control. micro-ROS XRCE-DDS introduces high dynamic heap allocation and large FreeRTOS thread stacks, frequently triggering out-of-memory panics and watchdog trips. UDP has a near-zero memory footprint with static buffers. |
| **Setup & Bring-up Velocity** | **25%** | **9 / 10** | **4 / 10** | **Toolchain Overhead:** Writing a custom `SystemInterface` in `ros2_control` requires ~180 lines of standard C++ with standard sockets. micro-ROS requires cross-compiling the micro-ROS client library, configuring RMW middleware, resolving transport matching, and managing the PC agent lifecycle. |
| **Team Learning Curve** | **20%** | **8 / 10** | **4 / 10** | **Cognitive Complexity:** The team is already learning MoveIt 2, ROS 2 Jazzy, and KiCad simultaneously. Option 1 isolates the microcontroller to simple procedural C (receive packet $\to$ update PCA9685). Option 2 forces the team to debug ROS 2 executor semantics, QoS profiles, and agent disconnects inside embedded C firmware. |
| **Debuggability & Observability** | **15%** | **10 / 10** | **5 / 10** | **Transparency:** UDP traffic can be sniffed and injected with standard command-line tools (`netcat`, `tcpdump`, Wireshark) without ROS 2 running. If a joint does not move, testing requires a simple terminal command. micro-ROS serializes data into CDR binary over XRCE sessions, making dropped sessions opaque to diagnose. |
| **Latency & Determinism** | **10%** | **8 / 10** | **7 / 10** | **Payload Overhead:** Direct UDP carries a fixed 24-byte payload with sub-millisecond serialization. micro-ROS introduces XRCE-DDS message framing, topic dispatching, and agent mediation over the wireless link. |
| **Weighted Total** | **100%** | **8.85 / 10** | **4.25 / 10** | **DECISIVE WINNER: Option 1 (PC `ros2_control` over UDP)** |

### Final Recommendation
**Implement Option 1: PC-side `ros2_control` hardware interface communicating via UDP.**  
Option 2 is logged as a future research extension in the final technical report, explicitly detailing why it was ruled out under the 2-week schedule constraint.

---

## 4. Multi-Link Network & Physical Topology

```
+-------------------------------------------------------------------------------------------------------------+
|                                         PC ROS 2 JAZZY ENVIRONMENT                                          |
|                                                                                                             |
|  +------------------------+      /camera/image_raw      +------------------------+                          |
|  |   video_receiver_node  | --------------------------> |  fruit_detector_node   |                          |
|  +------------------------+                             +------------------------+                          |
|              ^                                                       | /fruit/detected_pose                 |
|              | HTTP Stream                                           v                                      |
|  +------------------------+                             +------------------------+                          |
|  |  ros2_control_manager  | <-------------------------- | harvest_sequencer_node |                          |
|  | (arm_hardware_udp_if)  |   FollowJointTrajectory     | (Task State Machine)   |                          |
|  +------------------------+                             +------------------------+                          |
|         ^          |                                                 ^                                      |
|         | Feedback | Target Commands                                 | Planning & IK                        |
|         | (50 Hz)  | (50 Hz)                                         v                                      |
|         |          |                                    +------------------------+                          |
|         |          v                                    |   move_group (MoveIt2) |                          |
|     UDP Port 8888 Bridge                                +------------------------+                          |
+---------|----------|-------------------------------------------------|--------------------------------------+
          |          |                                                 |
          |          | Wi-Fi SoftAP (192.168.4.1:8888)                 |
          v          v                                                 |
+-------------------------------------------------------------+        |
|                  ESP32-S3-CAM ROBOT UNIT                    |        |
|                                                             |        |
|  Core 0: OV2640 Driver + HTTP Video Server                  |        |
|  Core 1: UDP Socket Server + ESP-NOW Link + FSM + Watchdog  |        |
|  Actuation: I2C (Wire) -> PCA9685 -> 7 Hobby Servos         |        |
+-------------------------------------------------------------+        |
          ^                                                            |
          | ESP-NOW (Ch 1, 20 Hz / 5 Hz)                               |
          v                                                            v
+-------------------------------------------------------------+  +-------------------+
|               ESP32-S3 HANDHELD CONTROLLER                  |  |       RViz2       |
|                                                             |  |  (Digital Twin)   |
|  4 ADC1 Joystick Axes + 2 Buttons + 16x4 I2C LCD Display    |  +-------------------+
+-------------------------------------------------------------+
```

### 4.1 Physical Radio Links
1. **Link 1: Handheld $\leftrightarrow$ Robot Unit (ESP-NOW)**
   - **Protocol:** Unicast ESP-NOW on **Wi-Fi Channel 1** (matching the AP).
   - **Handheld $\to$ Robot (20 Hz, 16 bytes):** Sequence ID, Mode byte, 4 normalized joystick axes (`int16_t`), button flags, CRC-16.
   - **Robot $\to$ Handheld (5 Hz, 12 bytes):** Robot 2S 18650 voltage, Handheld 1S 18650 voltage, Fault flags, 1-byte Fruit Reachability status (`0=N/A, 1=No Fruit, 2=Too Far, 3=In Reach`).
   - **Advantage:** Operates independently of router infrastructure with negligible transmission latency ($< 3\text{ ms}$).

2. **Link 2: Laptop $\leftrightarrow$ Robot Unit (Wi-Fi 802.11b/g/n SoftAP)**
   - **Network Config:** Robot unit configures internal SoftAP (`SSID: ROBOT_ARM_AP`, IP: `192.168.4.1`, Channel: 1). Laptop client is assigned `192.168.4.2`.
   - **Video Stream (Port 80 TCP):** OV2640 camera pinned to Core 0 transmits an HTTP multipart MJPEG stream at QVGA ($320\times240$) or VGA ($640\times480$) at 15–20 fps.
   - **Real-Time Control (Port 8888 UDP):** Bi-directional UDP communication pinned to Core 1 at 50 Hz.
     - Laptop $\to$ Robot (`24 bytes`): Magic bytes (`0xAA, 0x55`), sequence number, 6 joint position targets (milliradians as `int16_t`), 1 gripper command, CRC-16.
     - Robot $\to$ Laptop (`20 bytes`): Current joint positions, servo rail voltage, E-stop state, CRC-16.

---

## 5. Control Arbitration & Safety Architecture

### 5.1 Multi-Tier Arbitration Hierarchy
The system enforces a strict priority hierarchy to ensure human operator safety:
1. **Hardware Tier (Highest Priority):** The physical emergency stop switch directly breaks the $6\text{ V}$ servo power rail. Logic circuitry remains powered, allowing telemetry to report the tripped state.
2. **Handheld Sovereign Authority Tier:** The handheld controller mode switch (`JOINT A`, `JOINT B`, `ROS`, `DRIVE`) dictates operating mode.
   - If the handheld is in `JOINT A` or `JOINT B`, all incoming laptop UDP packets are dropped by the robot parser.
   - When set to `ROS MODE`, the robot accepts UDP trajectories from the laptop. However, touching any joystick axis or pressing either button on the handheld instantly breaks ROS control, freezes current angles, and drops the state machine into manual hold.
3. **Communication Watchdog Tier (300 ms Timeout):** If no valid packet arrives from the active controller (handheld in manual mode or laptop in ROS mode) for $> 300\text{ ms}$, the robot unit triggers `MODE_FAULT_ESTOP`, halts motion, locks all servo target angles to their last known valid positions, and flashes the visual fault LED.

---

## 6. ROS 2 Software Graph: Nodes, Topics, Services & Actions

Target Distribution: **ROS 2 Jazzy Jalisco** on **Ubuntu 24.04 LTS**.

### 6.1 Node Registry
1. `/controller_manager` (`ros2_control_node`): Manages controller lifecycles and hosts the custom `ArmUdpHardwareInterface` plugin.
2. `/robot_state_publisher`: Consumes `/joint_states` and broadcasts forward kinematic transforms (`/tf`, `/tf_static`) derived from the arm Xacro model.
3. `/joint_state_broadcaster`: Broadcaster plugin publishing joint angles from the hardware interface into the ROS 2 ecosystem.
4. `/arm_trajectory_controller`: `joint_trajectory_controller/JointTrajectoryController` executing planned trajectory splines for joints 1–6.
5. `/gripper_controller`: `position_controllers/GripperActionController` controlling gripper finger displacement.
6. `/move_group`: MoveIt 2 core node handling inverse kinematics (KDL/pick_ik), collision checking, and path planning (RRTConnect / Pilz LIN).
7. `/video_receiver_node`: OpenCV-based client consuming the HTTP MJPEG stream and converting frames to standard `sensor_msgs/msg/Image`.
8. `/fruit_detector_node`: Vision processing node running HSV color segmentation for ripeness, ArUco plane calibration, 3D position calculation, and reachability validation.
9. `/harvest_sequencer_node`: High-level Finite State Machine executing the automated sequence (`DETECT` $\to$ `PLAN_APPROACH` $\to$ `GRASP` $\to$ `RETRACT` $\to$ `PLACE`).

### 6.2 Topic Registry
| Topic Name | Message Type | Rate | Publisher $\to$ Subscriber | Description |
| :--- | :--- | :---: | :--- | :--- |
| `/joint_states` | `sensor_msgs/msg/JointState` | 50 Hz | `joint_state_broadcaster` $\to$ `robot_state_publisher`, `move_group` | Real-time joint positions reported from the robot. |
| `/robot_description` | `std_msgs/msg/String` | Latched | `robot_state_publisher` $\to$ All nodes | Arm URDF kinematic and collision definition. |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | 50 Hz | `robot_state_publisher`, `fruit_detector_node` $\to$ Core | Coordinate transform tree. |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | 20 Hz | `video_receiver_node` $\to$ `fruit_detector_node`, `rviz2` | Raw video frames from fixed mast camera. |
| `/fruit/detected_pose` | `geometry_msgs/msg/PoseStamped` | 10 Hz | `fruit_detector_node` $\to$ `harvest_sequencer_node` | 3D coordinate of ripe fruit in `base_link` frame. |
| `/fruit/reach_status` | `std_msgs/msg/UInt8` | 5 Hz | `fruit_detector_node` $\to$ `arm_hardware_udp` | Reach status relayed via UDP to Robot $\to$ Handheld LCD. |
| `/telemetry/robot_battery`| `sensor_msgs/msg/BatteryState`| 5 Hz | `arm_hardware_udp` $\to$ RViz / Diagnostics | Robot 2S 18650 battery voltage from ADC divider. |

### 6.3 Service Registry
| Service Name | Service Type | Server $\to$ Client | Purpose |
| :--- | :--- | :--- | :--- |
| `/compute_ik` | `moveit_msgs/srv/GetPositionIK` | `move_group` $\to$ `harvest_sequencer_node` | Validates target fruit reachability and calculates candidate joint solutions. |
| `/fruit_detector/calibrate_plane` | `std_srvs/srv/Trigger` | `fruit_detector_node` $\to$ Operator | Calibrates camera-to-base extrinsics via ArUco tabletop marker. |
| `/robot/emergency_stop` | `std_srvs/srv/Trigger` | `arm_hardware_udp` $\to$ Operator / Sequencer | Software trip that immediately halts UDP command streaming. |

### 6.4 Action Registry
| Action Name | Action Type | Server $\to$ Client | Purpose |
| :--- | :--- | :--- | :--- |
| `/arm_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | `arm_trajectory_controller` $\to$ `move_group`, `sequencer` | Executes time-parameterized trajectory splines. |
| `/gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | `gripper_controller` $\to$ `sequencer` | Actuates gripper fingers to targeted millimeter width. |

---

## 7. Packet Protocol Specification

Binary structures share common headers, packing attributes, and CRC-16-CCITT ($0\text{x}1021$) checksums.

```c
#include <stdint.h>

#define UDP_MAGIC_0 0xAA
#define UDP_MAGIC_1 0x55
#define UDP_PROTOCOL_VERSION 0x01

// Laptop -> Robot Command Packet (50 Hz, 24 bytes)
struct __attribute__((packed)) UdpJointCommandPacket {
    uint8_t  magic[2];       // 0xAA, 0x55
    uint8_t  version;        // 0x01
    uint16_t seq;            // Monotonic sequence number
    uint8_t  flags;          // Bit 0: E-Stop, Bit 1: Soft Enable
    int16_t  joint_targets[6]; // Joints 1-6 in milliradians (-3142 to +3142)
    int16_t  gripper_target;   // Gripper position: 0 (closed) to 1000 (open)
    uint8_t  reach_status;   // Relayed to handheld: 0=N/A, 1=None, 2=Far, 3=InReach
    uint8_t  reserved;       // Padding byte for 32-bit alignment
    uint16_t crc;            // CRC-16 across preceding 22 bytes
};

// Robot -> Laptop Telemetry Packet (50 Hz, 20 bytes)
struct __attribute__((packed)) UdpJointFeedbackPacket {
    uint8_t  magic[2];       // 0xAA, 0x55
    uint8_t  version;        // 0x01
    uint16_t seq;            // Sequence echo
    uint8_t  status_flags;   // Bit 0: Hardware E-stop, Bit 1: Handheld Active
    int16_t  joint_positions[6]; // Current joint angles (milliradians)
    uint16_t battery_mv;     // Robot LiPo voltage in millivolts
    uint16_t crc;            // CRC-16 across preceding 18 bytes
};
```

---

## 8. Complete System Architecture Diagram

```mermaid
flowchart TD
    subgraph Handheld["HANDHELD CONTROLLER (ESP32-S3)"]
        ADC["ADC1 Channels (GPIO 1, 2, 3, 4)\nBase, Shoulder, Elbow, Wrist Pitch"]
        BTN["Buttons (GPIO 5, 6)\nMode Switch & Grip Toggle"]
        LCD["16x4 I2C LCD (0x27)\nMode, J-Angles, Reach, Battery"]
        H_FSM["Handheld State Machine\n(JOINT A / JOINT B / ROS / DRIVE)"]
        H_ESPNOW["ESP-NOW Engine\n(Fixed Channel 1)"]
        
        ADC --> H_FSM
        BTN --> H_FSM
        H_FSM --> H_ESPNOW
        H_ESPNOW --> LCD
    end

    subgraph RF_Links["WIRELESS TRANSMISSION LAYER"]
        ESPNOW_LINK(("ESP-NOW (2.4 GHz, Ch 1)\n20 Hz Control / 5 Hz Telemetry\nUnicast MAC"))
        WIFI_LINK(("Robot SoftAP (802.11b/g/n, Ch 1)\nUDP Port 8888 (50 Hz Control)\nHTTP Port 80 (MJPEG Stream)"))
    end

    subgraph Robot["ROBOT UNIT (ESP32-S3-CAM)"]
        R_ESPNOW["ESP-NOW Receiver & Telemetry TX"]
        R_AP["Wi-Fi SoftAP (192.168.4.1)"]
        CAM["OV2640 Camera Sensor\n(Fixed Mast Mount)"]
        R_HTTP["HTTP Server (Core 0)\nMJPEG Stream (/stream)"]
        R_UDP["UDP Socket Server (Core 1)\nPort 8888 (Bi-directional)"]
        R_FSM["Arbitration Logic & 300ms Watchdog\n(Manual Joystick Override Priority)"]
        PCA["PCA9685 I2C Driver (0x40)\n12-bit PWM @ 50 Hz"]
        SERVOS["7x Hobby Servos\n(6 DOF Joints + 1 Gripper)"]
        PWR["Power & Safety\n2S 18650 Pack (BMS + USB-C Boost Charger)\n6V Buck (Servos) + 5V Buck (Logic)\nE-Stop Switch & P-MOSFET Protection"]

        CAM --> R_HTTP
        R_HTTP --> R_AP
        R_UDP <--> R_AP
        R_ESPNOW <--> R_FSM
        R_UDP <--> R_FSM
        R_FSM --> PCA
        PCA --> SERVOS
        PWR -.-> SERVOS
        PWR -.-> R_FSM
    end

    subgraph Laptop["LAPTOP RUNNING ROS 2 JAZZY (Ubuntu 24.04)"]
        subgraph Vision["Perception Subsystem"]
            VID_RX["video_receiver_node\n(HTTP MJPEG Client)"]
            FRUIT["fruit_detector_node\n(HSV Masking + ArUco Depth)"]
            VID_RX --> FRUIT
        end

        subgraph HighLevel["Coordination & Planning Subsystem"]
            TASK["harvest_sequencer_node\n(Pick-and-Place State Machine)"]
            MOVEIT["move_group (MoveIt 2)\n(Kinematics, Collision, RRTConnect)"]
            RSP["robot_state_publisher\n(/tf, /robot_description)"]
            RVIZ["RViz2 Visualization\n(Digital Twin Display)"]
            
            FRUIT -->|/fruit/detected_pose| TASK
            TASK <--> MOVEIT
            MOVEIT --> RSP
            RSP --> RVIZ
        end

        subgraph LowLevel["ros2_control Real-Time Subsystem"]
            CM["controller_manager"]
            TRAJ_CTRL["arm_trajectory_controller\n(FollowJointTrajectory)"]
            GRIP_CTRL["gripper_controller\n(GripperCommand)"]
            JSB["joint_state_broadcaster\n(/joint_states)"]
            UDP_HW["ArmUdpHardwareInterface\n(Custom SystemInterface Plugin)"]
            
            MOVEIT --> TRAJ_CTRL
            TASK --> GRIP_CTRL
            CM --> TRAJ_CTRL
            CM --> GRIP_CTRL
            CM --> JSB
            CM --> UDP_HW
            JSB --> RSP
        end
    end

    %% Inter-System Connections
    H_ESPNOW <==> ESPNOW_LINK
    ESPNOW_LINK <==> R_ESPNOW

    R_AP <==> WIFI_LINK
    WIFI_LINK <==> VID_RX
    WIFI_LINK <==> UDP_HW
```

---

## 9. Two-Week Schedule Triage: What to Cut First

If assembly, circuit wiring, or simulation milestones experience delays:
1. **Cut First: Autonomous Vision-Guided 3D IK Planning.**  
   Replace dynamic HSV targeting with **fixed taught Cartesian poses** (`APPROACH_PRESET`, `GRASP_PRESET`, `DROP_PRESET`). MoveIt still executes the pick-and-place trajectories in simulation and on the real arm, while the camera serves as a live visual display on RViz2.
2. **Cut Second: Gripper Current/Force Feedback.**  
   Drive the gripper servo to fixed binary pulse-width limits ($1000\ \mu\text{s}$ open, $1800\ \mu\text{s}$ closed). Mount compliant silicone or foam padding to the gripper jaws to prevent fruit bruising, avoiding analog current sensing.
3. **Cut Third: MoveIt Cartesian Jogging (`moveit_servo`).**  
   Retain joint-by-joint manual teleoperation using the handheld's internal firmware modes (`JOINT A`, `JOINT B`).

---

## 10. Assumptions, Risks & Physical Verification Checklist

### Assumptions Made
1. Both the ESP-NOW link and Wi-Fi SoftAP remain stable when coexisting on the ESP32-S3-CAM locked to Wi-Fi Channel 1.
2. The laptop Wi-Fi interface connects reliably to the robot's SoftAP with ping latency $< 15\text{ ms}$.
3. Ubuntu 24.04 LTS runs ROS 2 Jazzy and MoveIt 2 natively on hardware (not inside a high-latency virtual machine).

### Known Risks
- **Radio Bandwidth Saturation:** High-resolution video streaming over 2.4 GHz will create TCP congestion that starves UDP real-time control packets, causing periodic $300\text{ ms}$ watchdog trips. Frame resolution must be locked to QVGA ($320\times240$) or VGA ($640\times480$) with JPEG compression quality $\le 12$.
- **Camera Pin Multiplexing on ESP32-S3-CAM:** The OV2640 camera occupies GPIOs 4, 5, 18, 19, 21, 34, 35, 36, 37, 38, 39. Assigning I2C (PCA9685) to any camera pin will disable video streaming.
- **Compiler Struct Alignment:** Discrepancies between GCC 13/14 (x86_64) and GCC-Xtensa (32-bit MCU) will corrupt joint target values unless strict `__attribute__((packed))` is enforced.

### Physical Verification Checklist
- [ ] Connect laptop to `ROBOT_ARM_AP` and verify continuous ping round-trip time (`ping 192.168.4.1`) remains $< 15\text{ ms}$ while the camera stream is active in a browser.
- [ ] Verify that PCA9685 I2C lines (`SDA`, `SCL`) are wired to unallocated GPIOs on your specific ESP32-S3-CAM module before soldering.
- [ ] Verify that the $6\text{ V}$ servo rail and $5\text{ V}$ logic rail share a single common star ground point at the battery connector.
