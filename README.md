# B2-Brownie-Feeder

## Table of Contents

- [1. Project Overview](#1-project-overview)
- [2. System Operation](#2-system-operation)
- [3. System Architecture](#3-system-architecture)
- [4. Hardware Requirements](#4-hardware-requirements)
- [5. End-Effector Design](#5-end-effector-design)
- [6. STL Files and 3D Printing](#6-stl-files-and-3d-printing)
- [7. End-Effector Assembly Instructions](#7-end-effector-assembly-instructions)
- [8. Electronics and Wiring](#8-electronics-and-wiring)
- [9. End-Effector Control and Communication](#9-end-effector-control-and-communication)
- [10. Computer Vision](#10-computer-vision)
- [11. ROS2 Software and Motion Planning](#11-ros2-software-and-motion-planning)
- [12. System Visualisation](#12-system-visualisation)
- [13. Closed-Loop Operation](#13-closed-loop-operation)
- [14. Installation and Setup](#14-installation-and-setup)
- [15. Running the System](#15-running-the-system)
- [16. Safety Considerations](#16-safety-considerations)
- [17. Results and Testing](#17-results-and-testing)
- [18. Limitations and Troubleshooting](#18-limitations-and-troubleshooting)
- [19. Discussion and Future Work](#19-discussion-and-future-work)
- [20. Repository Structure](#20-repository-structure)
- [21. Contributors](#21-contributors)
- [22. References](#22-references)

## 1. Project Overview
This project serves the purpose of being an autonomous feeding robot for those lacking the physical capabilities to feed themselves. This system utilizes the UR5e arm with a depth finder camera and a custom end effector to grab food and place it in the mouth of a set target individual. Specifically brownies were the test case for this project, however could be applied to a variety of different food types. 

Core components of this project include:
- End-effector printing and electronic implementation
- GUI setup allowing for users to input a specified target person
- Case based motion planning, allowing for orientation to be dependent on food placement

**Project demonstration:** [Watch the complete robotic feeding demonstration](https://drive.google.com/file/d/1klpUUQ4sX0NInripgx_17U5h5N2e1qGc/view?usp=sharing)

## 2. System Operation
The assistive feeding robot arm operates through a system of interconnected processes. It combines computer vision, motion planning and end effector actuation that includes realtime pressure sensor feedback.

The system is managed through a graphical user interface (GUI), this manages the selection of the target individual that is identified through the end effector depth camera working in tandem with the systems computer vision. Once the user has been saved to the system, the same depth camera is utilized to identify brownie positions on the table, doing a sweep across the entire space to identify the smallest brownie. At the end of the full sweep the smallest brownie is picked up accounting for its orientation, leaving some brownie overhanging to be bitten. The secured brownie is registered as being held firmly using the pressure sensor, and is then brought to the mouth of the selected individual.

The system is designed to be flexible within its operating conditions so long as the user is within sight it will position and orient the end effector to the selected individual's mouth. Once a bite is taken the gripper will place the brownie down rescan for the smallest brownie and repeat the process.


## 3. System Architecture
ROS 2 serves as the overarching communication framework for the system, facilitating the exchange of information between key operational components such as the perception system, graphical user interface, motion planning system and custom end-effector.
The system is broken down into multiple connected subsystems, responsible for specific aspects of the feeding process. Collectively the system manages movement and end effector operation applying autonomous decision making based on the user interaction.

### 3.1 System Architecture Diagram
<p align="center">
  <img width="80%" alt="System Architecture Diagram" src="https://github.com/user-attachments/assets/6bae871c-a53a-4835-a6f4-6c46d7c11639" />
</p>

<p align="center">
  <em>Figure 3.1: System architecture illustrating the communication and integration between the hardware and software subsystems.</em>
</p>

### 3.2 Hardware Architecture

| Hardware Component | Responsibility |
| :--- | :--- |
| UR5e Robotic Arm | Physical positioning and movement of the end-effector. |
| RealSense RGB-D Camera | Acquisition of colour and depth information. |
| Ubuntu Computer | Execution of ROS2, perception algorithms, GUI and motion planning software. |
| ESP32 Microcontroller | End-effector control and wireless communication. |
| Servo Motor | Mechanical actuation of the gripping jaws. |
| Pressure Sensor | Measurement of contact during gripping. |
| Custom End-Effector | Physical interaction with the brownie. |



### 3.3 Software Architecture

| Software | Application Within the System |
| :--- | :--- |
| Ubuntu | Primary operating system. |
| ROS2 | Communication and integration between subsystems. |
| MoveIt 2 | Robotic motion planning and trajectory generation. |
| OMPL | Motion planning algorithms. |
| RViz | Real-time system visualisation. |
| YOLO | Brownie detection and segmentation. |
| PySide6 | Graphical user interface. |
| ESP32 Firmware | Embedded actuation, communication and sensor acquisition. |

#### 3.3.1 ROS2 System Integration
All of the robot logic is in a single ROS 2 package, `feeding_motion`, and the node `feeding_sequence` in it tracks the end-to-end feeding cycle. Since it is the only node allowed to move the arm, every other node reports to it, which ensures `feeding_sequence` only moves on to the next step after the right reply has arrived.

<p align="center">
  <img width="90%" alt="ROS 2 Node Graph" src="https://github.com/user-attachments/assets/5a3bbadc-81cb-441e-bb18-a6fa80e6400e" />
</p>

<p align="center">
  <em>Figure 3.2: ROS 2 nodes, topics, services and actions.</em>
</p>

**Nodes**

| Node | Language | Function |
| :--- | :--- | :--- |
| `feeding_sequence` | C++ | State machine that runs the sweep, pick, present and put back cycle. Every arm move is planned through MoveIt 2 and checked before the next step starts. |
| `brownie_selector` | Python | Collects every brownie seen during the table sweep and merges repeat views of the same brownie, then publishes the position, angle and size of the smallest one. |
| `gripper_bridge` | Python | Links ROS to the ESP32 over Wi-Fi (HTTP), resending the wanted claw state every 0.3 s until the ESP32 confirms it. |
| `force_sensor_bridge` | Python | Reads the pressure pad and publishes its level. |
| `feeding_vision_gateway2` | Python (PySide6) | Perception and operator GUI. Takes RealSense RGB-D input for YOLO brownie segmentation, YuNet face detection with SFace recognition and MediaPipe FaceMesh mouth state, and sends operator commands such as FEED and STOP to the state machine. |
| `move_group` (MoveIt 2) | C++ | Path planning (OMPL), straight-line paths and trajectory execution. |
| `ur_robot_driver` | C++ | Runs trajectories on the UR5e. |

**Interfaces**

| Interface | Type | Message | From → To | Purpose |
| :--- | :--- | :--- | :--- | :--- |
| `/vision/brownie_candidates_json` | Topic | `String` (JSON) | GUI →<br>selector | Every brownie in view,<br>with size and angle |
| `/feeding/brownie_top`<br>`/feeding/brownie_plate` | Topic | `PointStamped` | selector →<br>sequence | Chosen brownie top<br>and table point |
| `/feeding/brownie_yaw`<br>`/feeding/brownie_size` | Topic | `Float32`<br>`Vector3Stamped` | selector →<br>sequence | Brownie angle and size |
| `/vision/user_ok` | Topic | `Bool` | GUI →<br>sequence | Registered user matched |
| `/vision/mouth`<br>`/vision/mouth_open` | Topic | `PointStamped`<br>`Bool` | GUI →<br>sequence | Mouth position<br>and open state |
| `/vision/mouth_state`<br>`/vision/mouth_visible` | Topic | `String`<br>`Bool` | GUI →<br>logs | Mouth state<br>and visibility |
| `/feeding/gui_command` | Topic | `String` | GUI →<br>sequence | Operator commands<br>such as FEED and RESET |
| `/feeding/stop_latched` | Topic, 10 Hz,<br>transient local | `Bool` | GUI →<br>sequence | STOP flag and heartbeat,<br>3 s silence means HOLD |
| `/feeding/controller_stage`<br>`/feeding/controller_ack` | Topic | `String` | sequence →<br>GUI | Current stage<br>and replies |
| `/feeding/registration_pose_request`<br>`/feeding/registration_pose_ack` | Topic | `String` | GUI ↔<br>sequence | Photo pose for<br>registering a user |
| `/gripper/force/level` | Topic | `Int32` | pad bridge →<br>sequence | Pad reading,<br>150+ counts means held |
| `/gripper/state`<br>`/gripper/online` | Topic | `String`<br>`Bool` | gripper bridge →<br>GUI | Claw position<br>and link status |
| `/feeding/markers`<br>`/feeding/vision_markers`<br>`/vision/brownie_markers` | Topic | `MarkerArray` | sequence, selector,<br>GUI → RViz | Claw and<br>brownie markers |
| `/gripper/set` | Service | `SetBool` | sequence →<br>gripper bridge | Open or close, replies<br>once the ESP32 confirms |
| `/compute_cartesian_path` | Service | `GetCartesianPath` | sequence →<br>MoveIt | Straight-line moves near<br>the table and mouth |
| `/move_action` | Action | `MoveGroup` | sequence →<br>MoveIt | Plans a large move<br>with OMPL |
| `/execute_trajectory` | Action | `ExecuteTrajectory` | sequence →<br>MoveIt | Runs the chosen plan,<br>can be cancelled |
| `/scaled_joint_trajectory_controller/`<br>`follow_joint_trajectory` | Action | `FollowJointTrajectory` | MoveIt →<br>UR driver | Runs the trajectory<br>on the UR5e |

*Short names: GUI = `feeding_vision_gateway2`, selector = `brownie_selector`, sequence = `feeding_sequence`, pad bridge = `force_sensor_bridge`.*

Most data in the system streams constantly and only the latest value matters, which is why sensors and the GUI publish on topics. Gripper commands are different, since a lost or late command has a physical cost. For example, if a claw fails to fully open before the arm moves down to grab the brownie, the brownie will get crushed, so the gripper uses a service that replies once the ESP32 confirms the claw has reached its target angle. Similarly, the arm movements run as actions, since each movement takes several seconds and needs confirmation that it actually arrived at its location before moving on. Actions also allow the movement to be stopped midway, so the arm holds its position if  STOP in the GUI is pressed or the GUI suddenly shuts down.

**Custom interfaces:** no custom interface. The system uses the standard `std_msgs`, `geometry_msgs`, `std_srvs`, `visualization_msgs`, `moveit_msgs` and `control_msgs` types, and the brownie candidate list travels as JSON on a `String` topic, so the vision side can add new fields without a rebuild.

#### 3.3.2 Feeding State Machine
The system requires each stage to be completed before moving onto the next operational step, to complete all required tasks before the eventual feeding of the individual can happen. The program must have an identified individual chosen before it can begin the search for the smallest brownie using YOLO. Only after locating the brownie can it then enable the pickup command and only after that will it search for the user in real space using computer vision and facial recognition. 

The closed-loop feeding sequence, including feedback checks, state transitions, and failure recovery paths, is illustrated in **Figure 13.1 (Section 13)**.

### 3.4 Communication Architecture
| Source | Destination | Information Transmitted |
| :--- | :--- | :--- |
| RealSense Camera | Perception System | RGB and depth data. |
| Perception System | ROS2 | Brownie coordinates, orientation and size. |
| Perception System | ROS2 | User identity, mouth coordinates and mouth state. |
| GUI | ROS2 | Feed, stop and reset commands. |
| ROS2 | MoveIt 2 | Movement requests. |
| Robot Control System | UR5e | Planned trajectories. |
| ROS2 | ESP32 | Desired gripper state. |
| ESP32 | ROS2 | Command confirmation and pressure readings. |
| ROS2 | RViz | Robot state, coordinate frames and object markers. |

#### 3.4.1 Wired Communication
The system is set up with two key aspects that usualise wired communication through the ethernet and USB. Ethernet is utilized for active control over the arm itself, connecting the Ubuntu operating computer to the arm, while a USB connection is utilized for the depth sensor camera.

#### 3.4.2 Wireless Communication
Control over the gripper as well as feedback from the gripper is communicated wirelessly over a wifi server. The esp32 generates its own network that has an operating server allowing information to be communicated directly through the server that has been set up on the ESP. For this so long as the operating computer has access to the wifi, data can be sent via http links, and received the same way over the server. The current desired state of the arm whether open or closed is continuously sent to the esp, while the force output of the pressure sensor over the minimum threshold is continuously communicated back.


### 3.5 Coordinate Frames and Spatial Integration
All arm targets are planned in `base_link`. The claw (`tcp`) and camera frames are fixed offsets from `tool0`, so a calibration change only updates one link.

<p align="center">
  <img width="80%" alt="Coordinate Frames and Spatial Integration" src="https://github.com/user-attachments/assets/6181d618-f813-453a-a6a5-7720e8d386ce" />
</p>

<p align="center">
  <em>Figure 3.3: Coordinate frame hierarchy illustrating the spatial relationship between the robotic arm, end-effector and depth camera.</em>
</p>

| Frame | Parent | Offset (from `config/feeding_poses.yaml`) |
| :--- | :--- | :--- |
| `base_link` | | UR5e base, set by the driver |
| `tool0` | `base_link` | UR5e flange, set by the driver |
| `tcp` | `tool0` | 290.2 mm along the tool axis, (-8.5, 26.1) mm sideways, between the jaws |
| `feeding_realsense_color_optical_frame` | `tool0` | (-49.3, -89.5, 12.0) mm, (0.013, 0.032, -0.007) rad, z out of the lens |

The GUI marks each brownie and mouth point in the camera frame, and `brownie_selector` and `feeding_sequence` transform it into `base_link` with TF before planning. The `tcp` offset comes from a pivot fit, and the camera offset from a six-view calibration process.

### 3.6 Feedback and System Integration
The system is a feedback loop of information to correct and perfect both the movement and gripping force of the brownie. The computer vision finds the location of brownies using YOLO to identify the brownies with their shape and colour; this gives the size and orientation so it can position itself over the brownie to grab it. The system also utilizes the depth camera to find the distance from the table, which can allow the gripper to know its vertical position of the brownie in 3D space. Similarly the gripper takes the response to close and relays back pressure values to the ROS node, which are then used to stop the gripper from further squashing the brownie. This feedback loop also ensures user safety by applying safety stops for cases where a person might be in distress, such cases will be reported through the GUI for the user to either continue or halt the program.


## 4. Hardware Requirements
This assistive feeding system combines a variety of readily available, components and custom printable components that all be printed and assembled without the use of glue or adhesive. 

The following section describes the required components to build and construct the robotic system, including the computer vision equipment, the embedded electronics and the custom end effector components.  

### 4.1 Robotic Platform and Computing Hardware

| Component | Specification | Quantity | Source |
| :--- | :--- | :---: | :--- |
| Robotic Arm | Universal Robots UR5e | 1 | University supplied |
| Depth Camera | Intel RealSense D435i RGB-D | 1 | University supplied |
| Computer | Ubuntu-compatible workstation | 1 | University supplied |
| Wi-Fi Adapter | TP-Link TL-WN722N (2.4 GHz) or compatible | 1 | [TP-Link](https://www.tp-link.com/au/home-networking/high-power-adapter/tl-wn722n/) |
| Ethernet Cable | RJ45 Ethernet | 1 | Standard cable |
| Camera USB Cable | USB 3.0 | 1 | Supplied with camera |
| Robot Mounting Interface | UR5e quick-release interface | 1 | University supplied |

The Ethernet connection facilitates communication between the Ubuntu computer and the UR5e robotic arm, while Wi-Fi connection enables communication between the ROS2 system and the ESP32 microcontroller.

### 4.2 Electronic Components


| Component | Specification | Quantity | Source |
| :--- | :--- | :---: | :--- |
| ESP32 Microcontroller | Duinotech XC3800 (alternative) | 1 | [Jaycar](https://www.jaycar.com.au/duinotech-esp32-main-board-with-wi-fi-and-bluetooth/p/XC3800) |
| Servo Motor | FEETECH FT5330M, 35 kg·cm | 1 | [Core Electronics](https://core-electronics.com.au/feetech-ft5330m-aluminium-servo-35kg-cm.html) |
| Pressure Sensor | Jaycar XC3738, thin-film | 1 | [Jaycar](https://www.jaycar.com.au/arduino-compatible-thin-film-pressure-sensor/p/XC3738) |
| Electrolytic Capacitor | 2200 µF, 16 V, Low ESR | 1 | [Jaycar](https://www.jaycar.com.au/2200uf-16vdc-low-esr-electrolytic-capacitor/p/RE6318) |
| Prototype Power Supply | 5 V DC, 3 A | 1 | [Jaycar](https://www.jaycar.com.au/5v-dc-3a-slim-power-supply-7dc-plugs/p/MP3480) |
| Connecting Wires | WC6027 jumper leads | 1 pack | [Jaycar](https://www.jaycar.com.au/jumper-lead-mixed-pack-100-pieces/p/WC6027) |
| Programming Cable | USB-A to Micro-USB | 1 | [Jaycar](https://www.jaycar.com.au/usb-a-plug-cable-to-micro-usb-2-0-plug-cable-1m/p/WC7753) |

The ESP32 microcontroller is responsible for controlling the servo motor, acquiring pressure sensor readings and wireless communication with the ROS2 system.

The electrolytic capacitor is installed across the servo's power supply rails to improve electrical stability reducing transient voltage drops that occur during servo actuation, that can cause the active Wi-Fi range to drop significantly.

### 4.3 Mechanical Components

| Component | Model / Specification | Quantity | Purchase Link |
| :--- | :--- | :---: | :--- |
| Ball Bearing | JTEKT/Koyo 6205-2RS | 2 | [Applied Industrial Technologies](https://appliedau.com.au/product-details/bearings/ball-bearings/deep-groove-ball-bearings/6205-2rs/9c8b5698-d7c0-11ea-9e6c-567e73c68856) |
| Servo Horn | Compatible Metal Servo Horn | 1 | Included with Servo Motor |

#### 4.3.1 Bearing Specifications

| Specification | Details |
| :--- | :--- |
| Manufacturer | JTEKT/Koyo |
| Model Number | 6205-2RS |
| Bearing Type | Single-Row Deep Groove Ball Bearing |
| Inner Diameter | 25 mm |
| Outer Diameter | 52 mm |
| Width | 15 mm |
| Material | Steel |
| Seal Type | Double Rubber Seals |
| Quantity Required | 2 |
| Supplier | Applied Industrial Technologies |
| Purchase Link | [6205-2RS Ball Bearing](https://appliedau.com.au/product-details/bearings/ball-bearings/deep-groove-ball-bearings/6205-2rs/9c8b5698-d7c0-11ea-9e6c-567e73c68856) |

Both bearings are identical in specification. Their installation and integration into the gripping mechanism are detailed in the End-Effector Assembly section.


### 4.4 Custom-Machined Components

A custom-machined aluminium mounting plate is required to attach the end-effector to the UR5e robotic arm. Its design and integration is detailed in Section 5.3.

### 4.5 Required Tools and Manufacturing Materials

| Item | Category | Purpose |
| :--- | :--- | :--- |
| FDM 3D Printer | Equipment | Manufacturing printed end-effector components |
| ASA Filament | Material | Printing the custom mechanical components |
| Vertical Milling Machine | Equipment | Machining the aluminium mounting plate |
| Aluminium Stock | Material | Raw material for the mounting plate |
| Digital Callipers | Tool | Dimensional verification |
| Multimeter | Tool | Electrical testing and troubleshooting |
| Deburring Tool | Tool | Removing sharp edges and machining burrs |


## 5. End-Effector Design

### 5.1 Design Overview

The modular design allows the individual components to be assembled, disassembled and replaced without the use of permanent adhesives. The assembly utilises four twist locks, two per gripper arm, to hold them in place on the bearings. The assembly of these locks is described in Section 7.4 — Assembly Instructions.

The design allows a portion of the brownie to remain exposed beyond the gripping mechanism so that the selected individual can take a bite without biting on the gripper.

### 5.2 Mechanical Design

The gripping mechanism utilises a servo motor to actuate the two gripping arms through a single double boned gear. Two 6205-2RS bearings support the arms and allow them to rotate within the main end-effector body.

The servo is configured with two commanded positions:
- 0° — Gripper closed
- 90° — Gripper open

### 5.3 Sensor and Robot Integration

A thin-film pressure sensor is incorporated into the gripping mechanism to provide feedback when an object is grasped.

The end-effector is attached to the UR5e robotic arm through a machined aluminium mounting plate. This plate also provides a mounting point for the RealSense depth camera used by the computer vision system.

The CAD model for manufacturing the mounting plate is available in 6.2.


## 6. STL Files and 3D Printing

### 6.1 STL Files

The custom end-effector requires nine 3D-printed components, with a total of eleven individual printed components required to complete the assembly.

All components are 3D-printed using ASA filament through FDM additive manufacturing.

| Component | Material | Quantity | STL File |
| :--- | :--- | :---: | :--- |
| End-Effector Body | ASA | 1 | [Download STL](CAD/STL/EndEffectorBody.stl) |
| Left Arm | ASA | 1 | [Download STL](CAD/STL/LeftArm.stl) |
| Right Arm | ASA | 1 | [Download STL](CAD/STL/RightArm.stl) |
| Left Angled Pincer | ASA | 1 | [Download STL](CAD/STL/PinserGripperAngledLeft.stl) |
| Right Angled Pincer | ASA | 1 | [Download STL](CAD/STL/PinserGripperAngledRight.stl) |
| Servo Gear | ASA | 1 | [Download STL](CAD/STL/ServoGear.stl) |
| Servo Lock | ASA | 1 | [Download STL](CAD/STL/ServoLock.stl) |
| Top Lock | ASA | 2 | [Download STL](CAD/STL/TopLock.stl) |
| Bottom Lock | ASA | 2 | [Download STL](CAD/STL/BottomLock.stl) |
| **Total** | | **11** | |

**Important:** Two instances of the Top Lock and Bottom Lock components must be printed. All remaining components require only one instance.

All STL files can also be accessed through the [STL Directory](CAD/STL).

### 6.2 STEP Files

STEP files are provided to allow users to inspect, import and modify the mechanical design.

| Component | Description | STEP File |
| :--- | :--- | :--- |
| End-Effector Assembly | Complete mechanical assembly of the custom end-effector | [STEP Directory](CAD/STEP) |
| End-Effector Mounting Plate | Custom-machined aluminium mounting plate | [STEP Directory](CAD/STEP) |


## 7. End-Effector Assembly Instructions

### 7.1 Assembly Overview

This section describes the assembly of the mechanics of the custom End-Effector. The assembly consists of eleven 3D-printed parts, two 6205-2RS bearings, a servo motor and its corresponding horn.

<p align="center">
  <img width="48%" alt="Assembled End-Effector - Perspective 1" src="https://github.com/user-attachments/assets/6e8865ee-3126-459a-8c5a-978b8c0dbe5c" />
  <img width="48%" alt="Assembled End-Effector - Perspective 2" src="https://github.com/user-attachments/assets/e0b80a52-a240-4340-806a-c1286503ee15" />
</p>

<p align="center">
  <em>Figure 7.1: Fully assembled End-Effector shown from two different perspectives.</em>
</p>

### 7.2 Required Components

| Component | Quantity | Notes |
| :--- | :---: | :--- |
| EndEffectorBody | 1 | 3D-printed ASA component |
| LeftArm | 1 | 3D-printed ASA component |
| RightArm | 1 | 3D-printed ASA component |
| PinserGripperAngledLeft | 1 | 3D-printed ASA component |
| PinserGripperAngledRight | 1 | 3D-printed ASA component |
| ServoGear | 1 | 3D-printed ASA component |
| ServoLock | 1 | 3D-printed ASA component |
| TopLock | 2 | 3D-printed ASA component |
| BottomLock | 2 | 3D-printed ASA component |
| 6205-2RS Bearing | 2 | JTEKT/Koyo deep groove ball bearing |
| Servo Motor | 1 | FEETECH FT5330M |
| Servo Horn | 1 | Supplied with servo |
| Aluminium Mounting Plate | 1 | Machined component |

### 7.3 Exploded View
The exploded CAD view below demonstrates the mechanical assembly of the end effector system.

#### 7.3.1 Exploded View - Perspective 1

<img width="588" height="497" alt="Screenshot 2026-12-01 at 5 52 03 pm" src="https://github.com/user-attachments/assets/2ac3abf3-cb08-43ed-8add-6b63eb68b848" />


*Figure 7.2: Exploded view of the custom end-effector - Perspective 1.*

#### 7.3.2 Exploded View - Perspective 2

<img width="604" height="493" alt="Screenshot 2026-12-01 at 5 52 18 pm" src="https://github.com/user-attachments/assets/53eae46c-a493-4302-b798-4ef0ef24b034" />


*Figure 7.3: Exploded view of the custom end-effector - Perspective 2.*

#### 7.3.3 Exploded View - Perspective 3

<img width="608" height="469" alt="Screenshot 2026-12-01 at 5 52 34 pm" src="https://github.com/user-attachments/assets/6d54abc1-e832-4783-bbec-24e08ec30067" />


*Figure 7.4: Exploded view of the custom end-effector - Perspective 3.*


### 7.4 Assembly Instructions

#### Step 1 – Install Bearings

Insert the two 6205-2RS bearings into their respective bearing seats within each arm of the end-effector. Utilising a pusher may be required, as the bearings are designed to be a friction fit within the plastic housing.

#### Step 2 – Install Top Locks

Install the Top Locks, push them down into place and twist clockwise once flush with the base to lock the bearings in place.

#### Step 3 – Install Left and Right Pincer Grippers

Attach the PinserGripperAngledLeft and PinserGripperAngledRight components to the corresponding arm components by pushing them until they reach the base. This is also a friction fit, so it may require extra force or sanding to ensure the correct fit.

#### Step 4 – Install Arms onto Main Body

Lining the spur gears up so that the arms are parallel and equidistant, push the assembled arms down onto the protrusions of the Main Body Structure.

#### Step 5 – Install Bottom Locks

Push the locks onto the end protrusions until they are just above being flush with the bearings, and twist clockwise until firmly locked in place.

#### Step 6 – Install Servo Gear

Attach the aluminium horn to the servo output shaft, then push the Servo Gear onto the tip until flush. From here, there is the option to insert a screw through the hole in the gear protrusion to lock the gear in place. This, however, is not necessary, as the friction fit is already tight enough to hold the gear securely.

#### Step 7 – Install Servo into Main Body

The final step is to install the servo. For this, open the grippers slightly and slide the servo into the fitting slot. The bevel gear will slightly close the gripper as it fits in. Finally, slide the Servo Lock into place, with the wires coming through the slotted area in the Servo Lock.


## 8. Electronics and Wiring

### 8.1 Electronics Overview
The end-effector is centrally controlled utilising an ESP32. This manages commands communicated to it over Wi-Fi and then acts on those commands, instructing the servo as to the desired angle it should be at for opening/closing.

The ESP32 and servo are wired in parallel with the main 5 V power node. This is necessary to avoid drawing a large current through the ESP32 that could damage it.

The electronic system also utilises a pressure sensor. Values from this pressure sensor are relayed back to the ROS system over the same server network.

The final other component that has been applied is the electrolytic capacitor. This is placed in parallel across the ground and active of the servo, reducing the shock on the system when the servo activates. Without this capacitor, a sudden amount of current drawn to the servo can draw power away from the ESP32, causing the Wi-Fi to drop out.


<p align="center">
  <img width="90%" alt="End-Effector Electronics and Wiring" src="https://github.com/user-attachments/assets/eab295ea-946e-43e9-9262-4bbe4e65cd37" />
  
</p>

<p align="center">
  <em>Figure 8.1: End-effector electronics and wiring configuration.</em>
</p>

### 8.2 Electronic Components

| Component | Specification | Function |
| :--- | :--- | :--- |
| ESP32 | ESP32 Development Board | Embedded control and wireless communication |
| Servo Motor | FEETECH FT5330M | Actuation of the gripping mechanism |
| Pressure Sensor | Jaycar XC3738 | Gripping contact feedback |
| Electrolytic Capacitor | 2200 µF, 16 V | Power supply stabilisation |
| Prototype Power Supply | 5 V DC, 3 A | Electrical power supply |
| Connecting Wires | Jaycar WC6027 | Electrical connections |
| USB Cable | USB-A to Micro-USB | Firmware programming |

### 8.3 Electrical Wiring Diagram
<p align="center">
  <img width="90%" alt="End-Effector Electronics and Wiring" src="https://github.com/user-attachments/assets/3bba8873-6764-488a-8d92-ec440e0365af" />
</p>

<p align="center">
  <em>Figure 8.2: End-effector electronics and wiring configuration.</em>
</p>

### 8.4 ESP32 Pin Configuration

| ESP32 Pin | Connected Component | Function |
| :--- | :--- | :--- |
| GPIO 18 | Servo Signal Wire | PWM Output |
| GPIO 34 | Pressure Sensor Analogue Output | ADC Input |
| GND | Common Ground | Electrical Reference |
| Power Input | Power Supply | ESP32 Power |

### 8.5 Component Wiring Instructions

From the 5V power source connect the ground of the ESP32, the ground of the Servo and the Cathode(Short Leg) to the main ground of the power supply. Then connect the positive of the power supply to the 5V input of the ESP32, and the positive of the servo as well as the anode(Long Leg) of the electrolytic capacitor.  

After this the power to the pressure sensor should be set up by applying the 3V3 of the ESP to the Vin of the pressure sensor board. Then connect the GND of the pressure board to the GND of the ESP32.

Finally the signal pins form the servo and the Pressure sensor can be set, the pressure sensor should have its signal pin from the board connected to GPIO34 on the ESP and the signal pin from the servo can be connected to GPIO18. 

### 8.6 Power Supply and Electrical Stability

For operation any power supply will work so long as it is rated for 5V and at least 3A.

## 9. End-Effector Control and Communication

### 9.1 Control Overview
The ESP32 acts as an independent controller for the end-effector, it only takes in values and executes them then retrieves values from the onboard sensors and relays them back to the overarching ROS control system. So ROS determines the desired State of the gripping arm, then sends the current state it should be in directly to the arm over HTTP requests, this is sent continuously whether it should be open or closed. The purpose behind this is that in the event of the wifi dropping out when the ESP reconnects it will instantly know the current desired state, upon startup however the esp waits for a period of time to ensure it does not get outdated commands.

ROS communicates the desired state of the arm(open or close), this is then transformed into angels that is then sent to the servo if the arm is to be closed the servo gets an angle of zero degrees. If the gripper is to be open it gets an angle of 90 degrees.

The values from the pressure sensor are also relayed back through HTTP requests to ROS in a similar way, so long as the pressure is over a minimum threshold a continuous stream of pressure values will be sent. The amount of pressure this threshold is at can be set through ROS sending that value to the ESP. This value is saved permanently through non-volatile storage (NVS) ensuring that when the ESP is powered down the latest threshold requirement is saved.

### 9.2 Communication Architecture
<p align="center">
  <img width="95%" alt="Communication Architecture" src="https://github.com/user-attachments/assets/8888a3ad-8e4a-4725-b7a4-12fdc1db913e" />
</p>

<p align="center">
  <em>Figure 9.1: End-effector control and communication architecture between the ROS2 system and ESP32.</em>
</p>

### 9.3 Wireless Network Configuration

| Parameter | Configuration |
| :--- | :--- |
| Communication Medium | Wi-Fi |
| Communication Protocol | HTTP |
| Network Configuration | ESP32-hosted Access Point |
| Network Frequency | 2.4 GHz |
| IP Address | 192.168.4.1 |
| Server | ESP32 |
| Client | ROS2 / Ubuntu Computer |
| Network Name (SSID) | Brownie_Gripper |

### 9.4 Command Interface

| Command | HTTP Endpoint | Function |
| :--- | :--- | :--- |
| Open | `/open` | Opens the gripping mechanism |
| Close | `/close` | Closes the gripping mechanism |
| Pressure Feedback | `/force/read` | Retrieves pressure sensor readings |
| Threshold Configuration | `/force/threshold?counts=150` | Sets the pressure detection threshold to 150 ADC counts |
| State Feedback | `/gripper/state` | Reports the commanded gripper state |

### 9.5 Pressure Sensor Feedback

| Parameter | Configuration |
| :--- | :--- |
| Sensor | Jaycar XC3738 |
| ESP32 Input | GPIO 34 |
| Measurement Type | Analogue ADC Reading |
| Contact Threshold During Testing | 150 Counts |
| Recorded Brownie Grip Reading | 708+ Counts |
| Threshold Adjustment | Configurable through ROS2 |

### 9.6 Continuous Command Transmission

<p align="center">
  <img width="95%" alt="Continuous Command Transmission" src="https://github.com/user-attachments/assets/1bdf1b9a-6ef9-4d97-acfb-8a5c60e573a1" />
</p>

<p align="center">
  <em>Figure 9.2: Continuous command transmission, acknowledgement and fault recovery between the ROS2 system and ESP32.</em>
</p>


### 9.7 Startup and Fault Recovery

| Event | System Response |
| :--- | :--- |
| ESP32 Startup | Initialise the wireless access point. |
| Ubuntu Computer Connects | Begin the three-second startup waiting period. |
| Valid Command Received | Act on the requested gripper state. |
| No Command After Three Seconds | Default to the closed position (0°). |
| Wi-Fi Interruption | Resume processing commands following reconnection. |
| ESP32 Reboot | Recover the desired state through ROS2 command retransmission. |
| Command Confirmation Timeout | ROS2 halts progression of the feeding process. |


### 9.8 Firmware Installation
The ESP32 end-effector firmware can be accessed through the [Brownie Gripper Firmware](firmware) directory.


The firmware can be set up through the use of the boards manager in the Arduino IDE. Firstly the correct board esp32 by Espressif Systems is required, this can be found by accessing Tools then Boards Manager. 

Board:
https://espressif.github.io/arduino-esp32/package_esp32_index.json

Once imported the Brownie_Gripper.ino can be opened, ensuring it is in an overarching file of the same name. 

Before compiling and uploading eight libraries need to be installed as below:

| Library | Function | Installation |
| :--- | :--- | :--- |
| Arduino.h | Standard Arduino functionality | Included |
| WiFi.h | Wireless network communication | Included |
| WebServer.h | HTTP server and command handling | Included |
| ESP32Servo.h | Servo motor PWM control | Manual Installation |
| esp_system.h | ESP32 system functions and diagnostics | Included |
| freertos/FreeRTOS.h | Real-time operating system functionality | Included |
| freertos/task.h | Dual-core task management | Included |
| freertos/semphr.h | Task synchronisation and shared data protection | Included |

The firmware utilises the following header files:

```cpp
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>
#include <esp_system.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
```

The firmware requires an original dual-core ESP32 development board, such as the ESP32-WROOM-32. The ESP32-C3 and ESP32-S2 are not supported by this implementation.


The remaining libraries are included within the ESP32 board package and do not require separate installation.


### 9.9 Communication Testing and Validation

| Test | Result |
| :--- | :--- |
| Gripper Command Confirmation | 10/10 |
| Power Interruption Recovery | Successful |
| Wi-Fi Interruption Recovery | Successful |
| Combined Fault Recovery Tests | 2/2 |
| ESP32 Restarts During Command Tests | 0 |
| Pressure Sensor Feedback | Functional |

## 10. Computer Vision

The computer vision subsystem detects and locates brownies, identifies the selected user, and monitors their mouth position and opening state. It combines a custom-trained YOLO instance segmentation model, OpenCV face recognition, MediaPipe facial landmarks, and Intel RealSense RGB-D processing.

Visual measurements are published through ROS2 for use by the feeding controller.

### 10.1 RGB-D Camera and Image Acquisition

An Intel RealSense D435i camera mounted near the UR5e end-effector captures colour images and depth measurements. The camera is configured for 640 × 480 resolution at 15 FPS.

The RealSense SDK (`pyrealsense2`) aligns the depth stream with the colour image. OpenCV processes the resulting frames, while the camera intrinsics support conversion from image coordinates into three-dimensional measurements.

### 10.2 Brownie Detection and Segmentation

Brownie detection uses a custom-trained Ultralytics YOLO instance segmentation model. Instead of producing only bounding boxes, the model generates individual pixel masks for the detected brownies.

The processing pipeline includes:

1. Detecting brownies and generating segmentation masks.
2. Filtering predictions based on confidence.
3. Cleaning masks using morphological operations.
4. Removing duplicate or overlapping detections.
5. Tracking detections across successive frames.
6. Estimating brownie dimensions and selecting a target.

The implementation uses a confidence threshold of `0.36` and an inference image size of `640` pixels. CPU inference is throttled to approximately one inference every `0.35 s` to manage computational load.

![Brownie Detection](docs/images/brownie_detection.jpg)

*Figure 10.1: Brownie detection and instance segmentation using the custom-trained YOLO model.*

#### 10.2.1 Custom Dataset Collection and Model Training

The brownie segmentation model was trained specifically for the project using a custom dataset of brownie images captured with the Intel RealSense camera.

The trained weights are stored in:

`gui/models/brownie_best.pt`

The application loads the model through Ultralytics YOLO and also supports specifying alternative weights using the `BROWNIE_WEIGHTS` environment variable.

The original dataset and training annotations are separate from the runtime application. Training configuration and evaluation metrics should be documented using the original training records rather than estimated from demonstration screenshots.

#### 10.2.2 Segmentation Post-Processing

OpenCV and NumPy are used to process the segmentation masks.

A morphological closing operation using a `3 × 3` kernel reduces small gaps within the masks. Connected-component analysis removes unwanted fragments.

Overlapping predictions are compared using intersection-over-union (IoU) and containment measures, retaining the higher-confidence instance when duplicates are identified.

Temporal tracking is used to reduce false detections caused by isolated predictions.

### 10.3 Brownie Size Estimation and Selection

The segmented masks are combined with RealSense depth measurements to estimate brownie dimensions, positions and orientations.

#### 10.3.1 Geometric Measurement

The visible brownie boundary is extracted from its segmentation mask. Image moments estimate the object's centre, while a minimum-area rotated rectangle provides approximate length and width.

Depth values are sampled from within the segmented region to reduce contamination from the surrounding surface.

An approximate projected area is calculated as:

$$
A_{\mathrm{proj}} \approx \frac{A_{\mathrm{px}}Z^2}{f_xf_y}
$$

Where:

- $A_{\mathrm{px}}$ is the visible segmented area in pixels squared.
- $Z$ is the representative brownie depth in metres.
- $f_x$ and $f_y$ are camera focal lengths in pixels.

This is an estimate of the visible projected footprint, not a calibrated measurement of the brownie's physical surface area or volume.

#### 10.3.2 Orientation Estimation

Principal Component Analysis (PCA) is applied to the segmented contour to estimate the dominant image-plane direction.

The estimated orientation has a 180° ambiguity and is treated as a provisional image-plane angle rather than a complete 3D grasp orientation.

#### 10.3.3 Smallest-Brownie Selection

The detected brownies are ranked according to their estimated projected areas.

The brownie with the smallest valid projected footprint receives the highest selection priority.

The perception system also records detection confidence, estimated coordinates, dimensions and orientation validity.

This selection method does not guarantee that the chosen brownie has the smallest physical volume or mass.

### 10.4 Facial Detection and Recognition

The system uses OpenCV's YuNet and SFace models to identify the registered recipient.

**YuNet** detects faces and facial landmarks, while **SFace** generates feature embeddings for recognition.

Candidates are registered through the graphical user interface. During operation, the selected candidate's stored face representation is compared with embeddings from detected faces.

Cosine similarity is used with a configured recognition threshold of `0.45`.

When the selected user is successfully recognised, the corresponding recognition status is published to ROS2. Mouth measurements are associated with the recognised individual.

![Face Detection](docs/images/face_detection.jpg)

*Figure 10.2: Facial detection and recognition using the Gateway3 perception interface.*

### 10.5 Mouth Detection and State Estimation

MediaPipe Face Mesh is used to detect facial landmarks around the selected user's mouth.

Four landmarks are used for the opening measurement:

| Landmark | Description |
|---|---|
| 13 | Upper lip |
| 14 | Lower lip |
| 78 | Left mouth corner |
| 308 | Right mouth corner |

#### 10.5.1 Mouth-Opening Ratio

The normalised mouth-opening ratio is:

$$
R_{\mathrm{mouth}} =
\frac{\lVert P_{13}-P_{14}\rVert}
{\lVert P_{78}-P_{308}\rVert}
$$

Here, $P_i$ represents the image coordinates of landmark $i$.

The ratio compares vertical lip separation with mouth width, reducing sensitivity to the face's apparent size in the image.

The implementation uses these preliminary default parameters:

| Parameter | Value |
|---|---|
| Partial-open threshold | 0.12 |
| Full-open threshold | 0.26 |
| Open confirmation duration | 0.25 s |

The thresholds can be calibrated for individual users.

#### 10.5.2 Temporal Filtering and Classification

A rolling window of mouth-opening measurements is used to reduce fluctuations. The median of up to seven recent observations is used for state estimation.

| State | Interpretation |
|---|---|
| `OPEN` | Confirmed open condition |
| `PARTIAL` | Intermediate opening or unconfirmed open condition |
| `CLOSED` | Opening ratio below the partial threshold |
| `UNKNOWN` | No reliable mouth observation |

Missing or invalid facial observations are classified as `UNKNOWN`, rather than being interpreted as a closed mouth.

### 10.6 Three-Dimensional Localisation

The RealSense camera provides depth values that allow detected image points to be converted into three-dimensional camera-frame coordinates.

Using the pinhole camera model:

$$
X=\frac{(u-c_x)Z}{f_x}, \qquad
Y=\frac{(v-c_y)Z}{f_y}
$$

Where:

- $u$ and $v$ are image pixel coordinates.
- $c_x$ and $c_y$ are the camera principal-point coordinates.
- $f_x$ and $f_y$ are the focal lengths.
- $Z$ is the measured depth.

The application uses `rs2_deproject_pixel_to_point()` for this conversion.

#### 10.6.1 Brownie Localisation

The brownie position is estimated from the segmented object's centre and representative depth.

The system also estimates the surrounding support-surface depth. The difference between this surface depth and the detected brownie-top depth gives an approximate apparent height along the camera viewing axis.

This value is not a fully calibrated physical thickness measurement.

#### 10.6.2 Mouth Localisation

The mouth centre is estimated using facial landmarks and aligned depth measurements.

Depth is sampled around the lip region to avoid relying on potentially unreliable measurements from inside the open mouth.

Valid mouth localisation requires recognition of the selected candidate, reliable landmarks and usable depth measurements.

### 10.7 ROS2 Perception Output and Integration

The perception application communicates with the robot controller through the ROS2 node `feeding_vision_gateway2`.

The principal published outputs include:

| ROS2 Topic | Purpose |
|---|---|
| `/vision/brownie` | Selected brownie 3D position |
| `/vision/brownie_size_m` | Estimated brownie dimensions |
| `/vision/brownie_ranked_json` | Ranked brownie candidates |
| `/vision/brownie_image_yaw_deg` | Provisional brownie orientation |
| `/vision/user_ok` | Registered-user recognition status |
| `/vision/mouth` | Estimated mouth position |
| `/vision/mouth_delta` | Mouth displacement relative to a baseline |
| `/vision/mouth_open` | Confirmed mouth-opening observation |
| `/vision/mouth_state` | Mouth-state classification |
| `/vision/brownie_markers` | RViz visualisation markers |

Additional topics provide measurement-validity and candidate-selection information.

The published positions use the `feeding_realsense_color_optical_frame` coordinate frame.

The robot controller is responsible for transforming valid camera-frame measurements into the UR5e base frame before planning movements.

The perception implementation uses a maximum pose age of `0.60 s` to limit the use of stale observations.

Robot trajectory planning and execution remain the responsibility of the feeding controller.

### 10.8 Perception Testing and Demonstration

The perception system was demonstrated using the Intel RealSense camera for brownie segmentation, candidate recognition and mouth tracking.

The interface displays detected brownies, selected candidates, estimated coordinates and mouth-state information.

The project also includes a recorded robotic feeding demonstration.

The screenshots and demonstration recordings provide qualitative evidence of system operation. Quantitative detection accuracy should be reported separately using actual model evaluation results.

### 10.9 Dataset, Trained Model and Resources

The trained brownie segmentation model is included in the repository at:

`gui/models/brownie_best.pt`

The facial detection and recognition models are stored in the same `gui/models/` directory.

The original brownie training dataset, including training images and segmentation annotations, is not included in the runtime repository.

The application supports the `BROWNIE_WEIGHTS` environment variable for selecting an alternative brownie model.

---

## 11. ROS2 Software and Motion Planning

`feeding_sequence` runs each feeding cycle as a fixed sequence of steps, and each step must succeed before the next begins. If any check fails, the step is refused and the arm holds its position.

| Step | Move type | Purpose |
| :--- | :--- | :--- |
| Home | OMPL | Safe start pose, claw closed |
| Sweep | OMPL | 2 × 3 grid over the table, camera facing down |
| Pregrasp | OMPL | Claw level above the smallest brownie, turned to its long side |
| Grasp / Lift | Straight line | Down onto the brownie and back up |
| Prebite | OMPL | Stops in front of the mouth |
| Bite / Retract | Straight line | Slow approach to the mouth and back out |
| Put back | OMPL + straight line | Returns the brownie to where it was picked |

**Planning choices**

| Choice | Reason |
| :--- | :--- |
| IK from up to 12 seed guesses, starting from saved arm shapes | Keeps the arm in the same safe shape each cycle, with no elbow or wrist flips near the user |
| Joint window on every start, target and path | Stops the arm reaching poses that are unsafe or close to its limits |
| OMPL plans up to 8 times, any path tilting the claw over 15° is rejected, shortest kept | Keeps the brownie level and avoids long, sweeping routes |
| Straight lines in 5 mm steps, at least 98% planned, no joint jump over 0.5 rad | Predictable motion near the table and the face |
| Straight lines retimed to 5% speed | Slow, gentle approach to the brownie and the mouth |
| Claw turned to the brownie's long side, with the wrist pitched 17° to cancel the jaws' 17° bend | Jaws close across the short side and sit level with the table

## 12. System Visualisation

### 12.1 RViz Visualisation

RViz is used to visualise the robot’s real-time position, its planned movements and the safety boundaries around it, and is helpful in confirming the location of brownies and the current state of the system. 

| Display | Topic / source | What it shows |
| :--- | :--- | :--- |
| Robot model | `/robot_description`, `/joint_states` | Live UR5e pose with the custom claw attached to `tool0` |
| TF | `/tf`, `/tf_static` | `base_link`, `tool0`, `tcp` and camera frames |
| Planning scene | MoveIt 2 | Table, back and side walls and a person zone as collision objects the planner must avoid |
| Swept brownies | `/feeding/vision_markers` | Every brownie found in the sweep, labelled with its size. Green = next pick, orange = others, grey = cut off at the image edge |
| Feeding state | `/feeding/markers` | Brownie carried in the claw (shrinks once bitten), search area outline, mouth position and a live pad reading that turns green at 150 counts or more |
| Live detections | `/vision/brownie_markers` | Brownies in the current camera view |

<p align="center">
  <img width="80%" alt="RViz view of a pick" src="https://github.com/user-attachments/assets/0dab1888-2103-4b88-a059-fc9b4fefd2b0" />
</p>

<p align="center">
  <em>Figure 12.1: RViz view of the claw grabbing the selected brownie (green) with the two larger brownies (orange) left on the table.</em>
</p>

RViz is helpful in tuning the calibration and perception. Figure 12.1 shows the green marker on the brownie chosen for the pick, and on the real robot, if that marker sits on the real brownie, then the camera and `tcp` offsets are correct. The perception GUI complements RViz with the live camera feed, detection masks, mouth state and the current feeding stage.

### 12.2 Graphical User Interface

The system uses a Python-based graphical user interface developed with **PySide6 (Qt for Python)**. The Gateway3 v5.1 application provides a central interface for candidate registration, live perception monitoring, food selection, feeding requests, and operator safety controls.

The application is implemented in `gui/Gateway3_RealSense_Perception_v5_1.py` and communicates with the ROS2 system through the `feeding_vision_gateway2` node.

#### 12.2.1 Interface Layout and Live Monitoring

The interface combines operator controls, a live Intel RealSense camera feed, perception results, system status indicators, and a message log.

The camera display provides visual feedback from brownie segmentation, facial recognition, and mouth tracking. Additional status indicators display information such as the selected food, detected coordinates, mouth state, feeding stage, and software safety status.

![Gateway3 Graphical User Interface](docs/images/gui_interface.png)

*Figure 12.2: Gateway3 v5.1 graphical user interface showing operator controls, live perception, and system monitoring.*

#### 12.2.2 Candidate Registration and Recognition

The candidate management interface allows operators to register users and manage existing profiles. Face images can be captured through the camera or uploaded from an existing file.

Registered facial representations are used by the YuNet and SFace recognition pipeline to identify the selected recipient during feeding.

The operator selects a registered candidate and uses **APPLY USER** to activate recognition for that person.

#### 12.2.3 Food Selection and Perception

The operator selects **Brownie** from the food menu and clicks **APPLY FOOD** to activate the corresponding trained YOLO segmentation model.

The live perception interface displays detected brownies and their estimated positions, dimensions, and selection information. Face recognition and MediaPipe mouth tracking provide measurements associated with the selected user.

These measurements are published through the ROS2 interfaces described in Section 10.7.

#### 12.2.4 Feeding and Operator Controls

The main GUI controls are summarised below.

| Control | Function |
|---|---|
| APPLY USER | Activates recognition of the selected registered candidate. |
| APPLY FOOD | Loads and activates the selected food-detection model. |
| FEED | Requests a feeding cycle or begins a perception-only demonstration. |
| SOFTWARE STOP | Latches a software stop request and prevents further GUI feeding requests. |
| REQUEST RESET / RESET PREVIEW | Requests controller-approved reset or resets the perception-only demonstration. |
| REPORT DISTRESS / ALERT | Allows the operator to report suspected distress and trigger a software stop. |

The GUI also provides a system message log for displaying perception updates, controller responses, warnings, and operator actions.

#### 12.2.5 Perception-Only and Integrated Operation

The application supports two operating configurations:

- **Perception-only mode:** Runs camera-based brownie detection, facial recognition, mouth monitoring, and GUI demonstrations without transmitting robot movement commands.
- **Controller-enabled mode:** Allows feeding and stop requests to be communicated to the ROS2 feeding controller when the required integration and safety conditions have been established.

In controller-enabled mode, the robot controller must independently validate requests and confirm actions. The GUI does not directly authorise robot movement from camera observations alone.

#### 12.2.6 Safety and Operator Feedback

The **SOFTWARE STOP** control provides an operator-accessible method for requesting interruption of the feeding sequence. This is a software-level control and does not replace the physical emergency stop or the UR5e safety system.

The **REPORT DISTRESS / ALERT** control allows a user or operator to manually flag a suspected emergency. The application records the event and requests a software stop. Emergency messaging is simulated by default; automatic choking detection and guaranteed external alert delivery are not implemented.

The interface can also provide spoken status prompts using `espeak-ng` when the speech system is available.

Together, the GUI and RViz provide complementary views: RViz visualises the robot and planned movements, while Gateway3 displays live perception results and operator interaction.

## 13. Closed-Loop Operation

The full cycle is a closed loop, relying on feedback from sensors to decide its next move. Figure 13.1 shows each step of the cycle with the check that follows it, and if one fails, what its recovery path is instead of moving on to the next step. For example, a pad reading below 150 counts means the grip was missed, so the claw opens, lifts and returns to the table sweep, while a mouth that stays closed for 15 seconds leads the arm to put the brownie back rather than forcing the bite.

<p align="center">
  <img width="90%" alt="Closed-loop flowchart" src="https://github.com/user-attachments/assets/e3efef45-6c7d-45c0-a702-cfe0a477055e" />
</p>
<p align="center"><em>Figure 13.1: Feeding cycle with every check and its failure path.</em></p>

| Feedback | Source | Response |
| :--- | :--- | :--- |
| Brownies on the table | RealSense sweep → `brownie_selector` | Smallest brownie picked. An empty sweep ends the run at home |
| Grip | Pressure pad | 150 counts or more continues the cycle. A missed grip opens the claw, lifts and searches again |
| Gripper position | ESP32 state | Target resent until confirmed. No confirmation stops the arm safely |
| User's face | RealSense + face recognition | No face found puts the brownie back and returns home |
| Mouth open | MediaPipe mouth state | Voice prompt after 3 s. Still closed after 15 s puts the brownie back |
| Operator | GUI STOP and heartbeat | STOP halts the arm on the spot. No heartbeat for 3 s holds until RESET |
| Every move | MoveIt plan and execution result | A failed plan or execution stops the step instead of moving on |

This feedback allows the system to adapt in real time, whether that means retrying a missed grip, cancelling the feed if the mouth doesn't open, or stopping whenever a check is not confirmed to avoid an unsafe move.

## 14. Installation and Setup

Tested on Ubuntu 22.04 with ROS 2 Humble. The scripts expect the workspace at `~/feeding_ws`.

### 14.1 Option A: Setup Script (recommended)

```bash
sudo apt install ros-humble-ur ros-humble-moveit espeak-ng
git clone https://github.com/UNSW-MTRN4231/B2-Brownie-Feeder.git ~/feeding_ws
bash ~/feeding_ws/SETUP_LAB.sh
```

`SETUP_LAB.sh` is safe to run again and never deletes anything. It asks for the lab PC's `ROS_DOMAIN_ID` and adds it to `~/.bashrc`, builds `feeding_motion` and checks all programs and claw meshes installed. It then installs the vision GUI and its models into `~/feeding_project` along with a Python environment (`.venv_lab`) with the GUI libraries.

### 14.2 Option B: Manual Setup

**1. Dependencies and workspace**

```bash
sudo apt install ros-humble-ur ros-humble-moveit espeak-ng
git clone https://github.com/UNSW-MTRN4231/B2-Brownie-Feeder.git ~/feeding_ws
echo "export ROS_DOMAIN_ID=<lab PC domain ID>" >> ~/.bashrc
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "source ~/feeding_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```
**2. Build the arm code**

```bash
cd ~/feeding_ws
colcon build --symlink-install --packages-select feeding_motion
```

**3. Vision GUI**

```bash
mkdir -p ~/feeding_project/models
cp ~/feeding_ws/gui/*.py ~/feeding_ws/gui/*.sh ~/feeding_project/
cp ~/feeding_ws/gui/models/* ~/feeding_project/models/
python3 -m venv --system-site-packages ~/feeding_project/.venv_lab
~/feeding_project/.venv_lab/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
~/feeding_project/.venv_lab/bin/pip install 'numpy<2' 'mediapipe==0.10.21' 'PySide6==6.7.3' 'ultralytics==8.4.208' pyrealsense2
```

**4. Offline alternative for the GUI environment**

If a lab PC cannot download the GUI libraries, copy a working environment from another PC with a USB:

```bash
bash ~/feeding_ws/GUI_PACK.sh      # on the PC where the GUI works
bash ~/feeding_ws/GUI_UNPACK.sh    # on the new PC
```

### 14.3 Hardware Setup

| Device | Connection | Setting |
| :--- | :--- | :--- |
| UR5e | Ethernet | Robot IP `192.168.0.100`, External Control program loaded on the pendant |
| RealSense D435i | USB 3 | Mounted on the claw |
| ESP32 gripper | Wi-Fi access point | Join `Brownie_Gripper`, ESP32 at `192.168.4.1` (firmware in Section 9.8) |
| Servo and pad | ESP32 GPIO 18 and 34 | 5 V supply with a shared ground (Section 8) |


On a new PC, join the gripper network once and stop it taking over the robot's Ethernet route:

```bash
nmcli device wifi connect Brownie_Gripper password Orchard12345
sudo nmcli connection modify Brownie_Gripper ipv4.never-default yes ipv6.never-default yes
```

### 14.4 Configuration

| File / variable | Purpose |
| :--- | :--- |
| `config/feeding_poses.yaml` | Poses, joint window, calibration offsets and grip and safety thresholds, read at launch so no rebuild is needed |
| `config/full_loop.yaml` | Switches each vision input on or off for the full loop |
| `ROS_DOMAIN_ID` | Must match across every terminal and the GUI |
| `ROBOT_IP` | Overrides the default UR5e IP |
| `GATEWAY_TTS_PROMPTS` | `1` (default) for spoken prompts, `0` to turn them off |

### 14.5 Calibration

The claw and camera offsets from `tool0` are stored in `feeding_poses.yaml` (Section 3.6). `tcp_offset` and `tcp_side_offset` come from a pivot fit about a fixed point, and `camera_xyz` and `camera_rpy` from the guided routine `camera_calib.py`, which rejects views where the arm moved or the brownie was cut off (5.6 mm RMS).

## 15. Running the System

### 15.1 Option A: Launch Script (recommended)

With the UR5e and ESP32 gripper powered on, the whole system starts with one command:

```bash
bash ~/feeding_ws/START_FEEDING.sh run
```

The script opens a terminal tab each for the UR driver, MoveIt with RViz, gripper bridge, pressure pad, arm and vision GUI, and waits for each part to respond before starting the next, so no manual sequencing is needed. It also joins the `Brownie_Gripper` Wi-Fi itself. The only manual step is pressing **Play** on the pendant when the script asks.

| Mode | Command | Behaviour |
| :--- | :--- | :--- |
| Full run | `START_FEEDING.sh run` | Feeds continuously until the table is empty |
| Step | `START_FEEDING.sh` | Each arm move waits for confirmation, for testing |
| Plan only | `START_FEEDING.sh plan` | Plans every move in RViz without moving the arm |

### 15.2 Option B: Manual Launch

Each part can also be started by hand in its own terminal tab, in this order, waiting for each to finish loading before the next:

```bash
# 1. UR driver
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur5e robot_ip:=192.168.0.100 use_fake_hardware:=false launch_rviz:=false

# 2. On the pendant, press Play on External Control

# 3. MoveIt and RViz
ros2 launch ur_moveit_config ur_moveit.launch.py robot_ip:=192.168.0.100 ur_type:=ur5e launch_rviz:=true

# 4. Gripper Wi-Fi and bridges (one tab each)
nmcli connection up Brownie_Gripper
ros2 run feeding_motion gripper_bridge.py
ros2 run feeding_motion force_sensor_bridge.py

# 5. Arm (add step_mode:=false for a full run)
ros2 launch feeding_motion feeding_sequence.launch.py full_loop:=true gui:=true plan_only:=false

# 6. Vision GUI, once the arm prints "GUI mode: waiting for START"
bash ~/feeding_project/RUN_V51_WITH_ARM.sh
```
In the UNSW lab, steps 1 and 3 can also be started together with the course-supplied `4231_scripts/setupRealur5e.sh`, and by pressing Play on the pendant once the driver is up.

### 15.3 Registering a New User in the GUI

1. Press **+ ADD CANDIDATE**. The arm moves to its photo pose so the camera faces the person, then stops.
2. Enter the candidate's name and their emergency contact's name, phone number and relationship.
3. With the person looking at the camera, press **CAPTURE** once the GUI confirms the arm has stopped. A photo can also be added with **UPLOAD**.
4. Press **SAVE CANDIDATE**. The user then appears in the user list.

### 15.4 Operating the GUI

1. Select the user from the list (or register a new one first, see Section 15.3) and press **APPLY USER**.
2. Select **Brownie** and press **APPLY FOOD**.
3. Press **RESET** to clear any previous stop.
4. Press **FEED** to start the cycle.

**SOFTWARE STOP** in the GUI holds the arm on the spot, and the pendant e-stop stops the arm immediately at the hardware level.

### 15.5 Expected Behaviour

The arm sweeps the table, picks the smallest brownie and presents it at the user's mouth. Once the user bites and closes their mouth, it retracts, puts the rest back and repeats until no brownies remain, then returns home. Logs from every run are saved in `~/feeding_logs/latest`.

Example output from the launch script and the Arm tab:

Launch terminal:

```text
>>> 1/6 Robot driver
>>> 2/6 Pendant
>>> 3/6 MoveIt and RViz
>>> 4/6 Gripper
    OK  ESP32 answering
>>> 5/6 Arm (run)
>>> 6/6 Vision GUI
    OK  GUI starting: RUN_V51_WITH_ARM.sh
>>> READY
```

Arm tab, for one brownie fed and an empty table on the next sweep:

```text
GUI mode: waiting for START from the GUI (press FEED).
START accepted
>>> home
========== Brownie 1 of up to 50 ==========
>>> claw down, search the table
>>> claw level, right above the brownie
>>> open claw
>>> straight down onto the brownie
>>> close claw
  Pressure pad reads 708 counts (need 150): brownie held.
>>> straight up
>>> find the face
>>> stop in front of the mouth
>>> wait for an open mouth, then straight in
>>> hold until the mouth closes
>>> straight back out
>>> back above the plate spot
========== Brownie 2 of up to 50 ==========
>>> claw down, search the table
No brownie seen anywhere on the table. Going home.
>>> home (no brownies left)
Feeding sequence finished.
```

## 16. Safety Considerations

Safety is vital for this feeding robot as the arm operates near a person’s face, so it has been built into several layers of the system, with failed checks stopping the arm instantly. 

| Layer | Measure | Value |
| :--- | :--- | :--- |
| Workspace | Table, back wall, side wall and a person zone are collision objects in the planning scene, so no plan can pass through them | Person zone 0.60 × 0.50 × 1.20 m |
| Joint limits | Every start, target and path must stay inside a joint window, which stops the arm swinging the long way around the table and keeps the elbow clear of the pendant's safety plane | Per joint, in `feeding_poses.yaml` |
| Arm shape | IK starts from saved safe arm shapes, and straight-line paths are refused if any joint jumps (wrist flip) | Max joint step 0.5 rad |
| Speed | Large moves run slowly, and approaches near the table and the face run even slower | 10% large moves, 5% approaches |
| Approach to the face | The claw only moves in once the mouth is open, and the jaw tips stop short of the mouth point. If the mouth stays closed, the brownie is put back | Waits up to 15 s, tips stop about 3 cm away |
| Leaving the face | The arm holds until the mouth closes, with a time limit so it never waits indefinitely | Holds 2 to 10 s |
| Voice prompts | The GUI speaks to the user, so they know what the arm expects or that it has stopped | "Please open your mouth" after 3 s, "Stop requested" on STOP |
| Gripper | The arm only moves on once the ESP32 confirms the claw position, and the ESP32 closes the claw by default after a restart | Confirmed before every move |
| Operator | GUI SOFTWARE STOP holds the arm on the spot, and the stop stays latched until RESET | Latched STOP |
| Lost GUI | The GUI sends a heartbeat, so if it crashes or disconnects the arm holds until RESET | 3 s timeout |
| Hardware | The pendant e-stop and the UR5e's own safety planes work independently of ROS | Always active |

Additionally, the stop flag uses transient local QoS, which means any node that restarts still receives the latest STOP state right away, to ensure a restart cannot clear a stop by accident.


## 17. Results and Testing

The autonomous brownie feeding system was evaluated through component-level tests and an integrated feeding demonstration. Testing covered the end-effector, communication interfaces, computer vision, GUI, and coordinated robotic feeding sequence.

### 17.1 Hardware and Communication Testing

The ESP32-based end-effector and its communication interfaces were tested for command confirmation, feedback, and recovery from interruptions.

| Test | Result |
|---|---|
| Gripper command confirmation | 10/10 successful |
| Power interruption recovery | Successful |
| Wi-Fi interruption recovery | Successful |
| Combined fault recovery | 2/2 successful |
| ESP32 restarts during command tests | 0 |
| Pressure sensor feedback | Functional |
| Camera calibration | 5.6 mm RMS error across 6 views |

The pressure sensor was used to confirm brownie contact during gripping. A contact threshold of 150 ADC counts was used in the feeding controller.

The detailed communication test results are also reported in Section 9.9.

### 17.2 Computer Vision Testing

The computer vision subsystem was demonstrated using the Intel RealSense D435i camera and the custom-trained YOLO segmentation model.

The detection interface successfully displayed multiple brownie candidates, including a demonstration with three brownies. Segmentation masks, estimated positions, dimensions, and candidate rankings were visualised in the application.

Facial detection and recognition were demonstrated using the YuNet and SFace models. MediaPipe facial landmarks were used to estimate mouth position and classify mouth-opening states.

These demonstrations verified the operation of the perception pipeline, but they do not constitute a formal statistical evaluation of detection accuracy.

### 17.3 GUI and ROS2 Communication

The Gateway3 v5.1 PySide6 interface was used for candidate selection, food selection, live perception monitoring, and operator commands.

The interface displayed system status, camera observations, perception measurements, and messages from the ROS2 integration.

Perception-only testing allowed the vision and GUI functions to be demonstrated independently of robot movement. Controller-enabled operation connected these functions to the feeding sequence.

### 17.4 Integrated Robotic Feeding Demonstration

The integrated system demonstrated the coordinated feeding workflow using the UR5e robotic arm, custom end-effector, Intel RealSense camera, and ROS2 motion controller.

The demonstrated sequence included workspace scanning, brownie selection, grasping, movement towards the selected user, feeding interaction, and recovery or return movements.

MoveIt 2 and RViz were used to visualise the robot state, planned trajectories, and relevant perception information.

A recorded demonstration provides visual evidence of the integrated system.

**Project demonstration:** [Watch the complete robotic feeding demonstration](https://drive.google.com/file/d/1klpUUQ4sX0NInripgx_17U5h5N2e1qGc/view?usp=sharing)

### 17.5 Testing Scope

The results demonstrate functional integration of the project's major subsystems under the tested laboratory conditions.

The project did not establish formal clinical safety certification, large-scale user testing, or comprehensive statistical benchmarks for computer vision accuracy.

Further evaluation would be required before the system could be considered suitable for unsupervised assistive feeding.


## 18. Limitations and Troubleshooting

The autonomous brownie feeding system was developed and tested as a laboratory prototype. Although the major hardware, computer vision, and ROS2 components were demonstrated, several limitations remain.

### 18.1 System Limitations

**End-Effector and Integration Limitations Observed During Testing**

| Known Limitation | Effect |
|---|---|
| The open claw is wider than a brownie | A brownie sitting immediately beside the selected one may be pressed by the jaws, so sufficient spacing between brownies is required. |
| The claw obstructs the camera after closing | Once the claw closes, visual confirmation of the grasp is unavailable. The system therefore relies on pressure sensor feedback. |
| The gripper communicates over Wi-Fi | Weak connectivity may delay command confirmation. The communication bridge retries commands until the ESP32 responds. |
| Camera or claw calibration can drift | Mechanical movement of the camera or claw mounting can introduce positional errors. Small offsets may require calibration adjustments, while larger errors require recalibration. |

**Additional System Limitations**

| Area | Limitation |
|---|---|
| Food detection | The custom YOLO model was trained specifically for brownies. Detection performance may decrease with different foods, lighting conditions, backgrounds, or occlusions. |
| Size estimation | Brownie ranking uses estimated projected area and depth information, rather than a direct measurement of physical volume or mass. |
| Camera and depth sensing | Reflective surfaces, missing depth measurements, camera occlusion, and inaccurate calibration can affect 3D localisation. |
| Facial recognition | Recognition depends on camera visibility, registration quality, lighting, and the selected user's facial appearance. |
| Mouth detection | MediaPipe mouth measurements may become unreliable with head rotation, occlusion, motion, or invalid facial landmarks. |
| Motion planning | Robot movements depend on accurate coordinate transformations, collision geometry, and successful trajectory planning. |
| Gripper feedback | The pressure threshold provides a contact indication but does not guarantee a mechanically secure grasp in every situation. |
| Communication | Camera disconnection, Wi-Fi interruptions, or ROS2 communication failures can prevent normal operation. |
| Safety monitoring | Automatic choking detection, medical distress recognition, and external emergency notifications were not implemented in the final prototype. |

The system is intended for supervised laboratory demonstrations and has not been validated for unsupervised assistive feeding.

### 18.2 Troubleshooting

The following checks can help identify common problems during setup and operation.

**Integrated-System Troubleshooting from Laboratory Testing**

| Problem | Recommended Action |
|---|---|
| System hangs or fails to start | Run `STOP_FEEDING.sh`, followed by `START_FEEDING.sh`. |
| GUI displays `NO CONTROLLER ACK` | The FEED command may have been sent before the controller was ready. Press RESET, then FEED again. |
| `Execute request aborted` appears immediately | Check that the robot is enabled by pressing Play on the UR5e pendant, then press RESET and FEED. |
| GUI detects a brownie but the controller reports `No usable brownie` | Check that all ROS2 terminals use the same `ROS_DOMAIN_ID`. |
| The gripper misses the selected brownie | Repeat the grasp-point calibration. If the error varies with brownie orientation, check the tool-point calibration. |
| Gripper reports `rejoining Wi-Fi` | Check the wireless connection and verify ESP32 connectivity using `ping 192.168.4.1`. |
| Robot stops responding after joining the gripper Wi-Fi network | Apply the `never-default` network configuration command documented in Section 14.3. |

**Additional Subsystem Troubleshooting**

| Problem | Possible cause | Recommended action |
|---|---|---|
| RealSense camera unavailable | USB connection or camera access problem | Check the camera connection, device permissions, and RealSense SDK detection. |
| Brownies are not detected | Incorrect model path, unsuitable lighting, or missing camera frames | Verify `gui/models/brownie_best.pt`, confirm the live camera feed, and inspect the segmentation output. |
| Face recognition fails | User not registered, poor image quality, or insufficient similarity | Confirm the selected candidate, registration data, camera visibility, and recognition results. |
| Mouth state remains `UNKNOWN` | Facial landmarks or valid depth measurements are unavailable | Check face visibility, camera position, lighting, and RealSense depth data. |
| Incorrect brownie or mouth coordinates | Calibration or coordinate-frame transformation issue | Verify the camera calibration and the relevant ROS2 TF transforms. |
| GUI does not communicate with ROS2 | Nodes are not running or ROS2 environment settings differ | Check running nodes, topic availability, and `ROS_DOMAIN_ID`. |
| Robot motion is rejected | Planning, collision, safety, or perception-validity check failed | Inspect the controller logs, MoveIt 2 planning scene, and current sensor measurements. |
| Gripper does not respond | ESP32 connection, servo, or command interface problem | Verify power, Wi-Fi connectivity, firmware status, and gripper command feedback. |
| Grasp confirmation fails | Insufficient contact pressure or unsuitable grasp position | Inspect pressure readings and check the end-effector alignment before retrying. |
| Feeding stops unexpectedly | Operator stop, GUI heartbeat timeout, or controller safety check | Review the displayed stop reason and follow the documented reset procedure. |

### 18.3 Recovery and Safe Restart

When a failure occurs, the operator should first identify the cause using the GUI status indicators, ROS2 logs, and hardware feedback.

A software stop must not be bypassed by simply restarting the GUI. The controller's required reset conditions must be satisfied before another feeding request is accepted.

Where applicable, perception-only testing can be used to check camera, detection, recognition, and mouth-tracking functions without commanding robot movement.

The UR5e's physical emergency stop and hardware safety mechanisms remain independent of the GUI software controls.


## 19. Discussion and Future Work

### 19.1 Discussion

The project demonstrates the integration of computer vision, robotic motion planning, custom end-effector hardware, and operator interaction into an autonomous brownie feeding system.

The custom YOLO segmentation model enables the robot to detect and compare multiple brownies, while the Intel RealSense camera provides depth information for three-dimensional localisation. YuNet and SFace support registered-user recognition, and MediaPipe landmarks provide mouth-position and opening-state measurements.

These perception outputs are integrated with the ROS2 feeding controller, which coordinates motion planning, gripping, feeding, and recovery operations. The PySide6 graphical interface provides a central point for user registration, live monitoring, feeding requests, and software safety controls.

The completed prototype demonstrates how these technologies can work together in a supervised laboratory environment. However, the system remains dependent on reliable perception, camera calibration, communication, and operator supervision.

### 19.2 Future Work

Several improvements could extend the system's functionality, reliability, and safety.

#### 19.2.1 Audio-Based Distress Detection

A planned feature was an automatic distress-detection system using a Convolutional Neural Network (CNN) trained on audio recordings of coughing, choking-like sounds, and other relevant distress indicators.

The intended system would continuously analyse microphone input during feeding and request a software stop when a potentially dangerous event was detected.

This feature was not completed in the final prototype due to project time constraints. The current GUI instead provides a manual **REPORT DISTRESS / ALERT** control that records the reported event and requests a software stop.

Future development would require a suitable audio dataset, model training, evaluation of false alarms, and careful validation before the detector could be relied upon in a safety-related application.

#### 19.2.2 Emergency Contact Notifications

Another planned improvement is to notify a registered emergency contact when a feeding operation is interrupted by a reported or detected distress event.

An authorised messaging service, such as the WhatsApp Business Platform, could potentially be integrated to deliver notifications to contacts who have consented to receive them.

The final implementation does not automatically send WhatsApp messages or other external emergency notifications.

#### 19.2.3 Improved Food Detection and Measurement

The custom YOLO model could be expanded using additional training images captured under different lighting conditions, camera angles, and backgrounds.

Future development could support different food categories and improve size estimation through more accurate RGB-D geometry, surface reconstruction, and three-dimensional volume estimation.

#### 19.2.4 Improved User Tracking and Interaction

Face recognition and mouth localisation could be improved to handle larger head movements, temporary occlusions, and changes in lighting.

Additional voice-command recognition could allow users to request feeding, pause operation, or interact with the system without relying entirely on the graphical interface.

Voice commands would be a separate feature from the proposed CNN-based audio distress detector.

#### 19.2.5 Motion Planning and Grasp Reliability

Further work could improve grasp planning, end-effector alignment, collision avoidance, and recovery from unsuccessful pickups.

More extensive testing with different brownie dimensions, positions, and orientations would help evaluate the robustness of the feeding sequence.

#### 19.2.6 Safety Validation and User Testing

The system would require more extensive safety evaluation before use beyond supervised laboratory demonstrations.

Future validation should include repeated feeding trials, communication-failure testing, perception-error handling, emergency-stop verification, and user-centred assessments.

The current prototype is a research and educational demonstration, not a clinically validated assistive feeding device.


## 20. Repository Structure

```text
B2-Brownie-Feeder/
├── README.md
├── .gitignore
├── SETUP_LAB.sh              # One-time setup: ROS domain, build, vision GUI environment
├── START_FEEDING.sh          # Single command that launches the whole system
├── RESTART.sh                # Restarts one part (e.g. the arm or GUI) without a full relaunch
├── NEXT.sh                   # Advances one move in step mode
├── STOP_FEEDING.sh           # Stops every node cleanly
├── GUI_PACK.sh               # Copies a working GUI Python environment onto a USB
├── GUI_UNPACK.sh             # Installs that environment on a new PC, no internet needed
├── CAD/
│   ├── STEP/                 # End-effector and mounting plate assemblies
│   └── STL/                  # Printable end-effector parts
├── firmware/
│   └── Brownie_Gripper.ino   # ESP32 claw and pressure pad firmware
├── gui/                      # Vision GUI (perception, face and mouth detection, operator controls)
│   ├── Gateway3_RealSense_Perception_v5_1.py
│   ├── RUN_V51_WITH_ARM.sh
│   ├── gateway3_brownie_v5.py
│   ├── RUN_V51_PERCEPTION_ONLY.sh
│   └── models/
│       ├── brownie_best.pt
│       ├── face_detection_yunet_2023mar.onnx
│       └── face_recognition_sface_2021dec.onnx
├── docs/
│   └── images/
│       ├── brownie_detection.jpg
│       ├── face_detection.jpg
│       └── gui_interface.png
│
└── src/feeding_motion/       # ROS 2 package
    ├── src/feeding_sequence.cpp      # State machine and motion planning
    ├── scripts/
    │   ├── brownie_selector.py       # Picks the smallest brownie from the sweep
    │   ├── gripper_bridge.py         # ROS ↔ ESP32 over Wi-Fi
    │   ├── force_sensor_bridge.py    # Pressure pad reading
    │   ├── camera_calib.py           # Guided camera calibration
    │   ├── fake_vision.py            # Test stand-in for the vision GUI
    │   └── fake_gui.py               # Test stand-in for the GUI buttons
    ├── config/
    │   ├── feeding_poses.yaml        # Poses, limits, calibration and thresholds
    │   ├── full_loop.yaml            # Vision inputs used in the full loop
    │   └── single_run.yaml           # Settings for a single feed without the loop
    ├── launch/feeding_sequence.launch.py
    ├── meshes/                       # Claw open and closed meshes for RViz and collision checks
    ├── CMakeLists.txt
    └── package.xml
```

| Directory | Contents |
| :--- | :--- |
| `CAD/` | STEP assemblies of the end-effector and mounting plate, and the STL files for printing each part |
| `firmware/` | ESP32 firmware for the claw servo, pressure pad and Wi-Fi access point |
| `gui/` | Vision GUI for brownie, face and mouth detection and the operator controls, with its trained models |
| `docs/` | Project screenshots and documentation, including brownie detection, face detection, and GUI images. |
| `src/feeding_motion/` | ROS 2 package with the state machine, bridges, brownie selector, configuration, launch file and claw meshes |
| Top-level scripts | One-time setup, single-command launch, and helpers for restarting, stepping and stopping |

## 21. Contributors

This project was developed by Team B2 as part of MTRN4231 at the University of New South Wales (UNSW Sydney).

| Team Member | Main Contributions |
|---|---|
| Chacko J. Pallickal | Custom YOLO brownie dataset and model training, RGB-D computer vision, facial recognition, mouth tracking, PySide6 GUI development, and ROS2 perception integration. |
| Parth Patel | UR5e robot motion planning, MoveIt 2 integration, feeding state machine, ROS2 coordination, and overall system integration. |
| Mitchell | Mechanical design, end-effector CAD, 3D-printable components, assembly, and mechanical documentation. |

System integration, laboratory testing, and final demonstrations were collaborative team activities.

## 22. References

The following documentation and software resources were used during the development of the autonomous brownie feeding system.

1. [ROS2 Humble Documentation](https://docs.ros.org/en/humble/index.html) — ROS2 middleware and communication interfaces.
2. [MoveIt 2](https://moveit.picknik.ai/) — Robot motion planning and manipulation.
3. [Open Motion Planning Library (OMPL)](https://ompl.kavrakilab.org/) — Motion-planning algorithms.
4. [Universal Robots ROS2 Driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver) — UR5e robot integration.
5. [Intel RealSense SDK](https://github.com/IntelRealSense/librealsense) — RGB-D camera processing and depth measurements.
6. [Ultralytics YOLO Segmentation](https://docs.ultralytics.com/tasks/segment/) — Brownie instance segmentation.
7. [OpenCV Zoo](https://github.com/opencv/opencv_zoo) — YuNet face detection and SFace recognition models.
8. [MediaPipe](https://github.com/google-ai-edge/mediapipe) — Facial landmark detection and mouth tracking.
9. [Qt for Python (PySide6)](https://doc.qt.io/qtforpython-6/) — Graphical user interface development.
10. [NumPy](https://numpy.org/doc/stable/) — Numerical processing.
11. [Arduino ESP32 Documentation](https://docs.espressif.com/projects/arduino-esp32/en/latest/) — End-effector firmware development.
12. [eSpeak NG](https://github.com/espeak-ng/espeak-ng) — Spoken system prompts.

### Acknowledgement

Developed as part of MTRN4231 at UNSW Sydney.
