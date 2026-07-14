# Assignment 1: AI System Specification
**Course**: Introduction to Artificial Intelligence  
**Topic**: PEAS Framework and Task Environment Analysis  
**Selected System**: Option A — An Automated Warehouse Sorting Robot  

---

## Task 1: PEAS Specification

The formal description of the Automated Warehouse Sorting Robot (similar to Amazon Robotics Kiva systems) is defined using the **PEAS (Performance, Environment, Actuators, Sensors)** framework:

### 1. Performance Measure (How success is measured)
To evaluate the efficacy and safety of the warehouse sorting robot, we define five key quantitative metrics:
* **Sorting Throughput (packages/hour)**: The total number of packages successfully scanned, transported, and deposited into their correct sorting bins per hour.
* **Sorting Accuracy (%)**: The ratio of correctly sorted packages to the total packages sorted. The target operational standard is $\ge 99.9\%$.
* **Safety / Collision Rate**: The number of physical collisions, near-misses, or emergency safety stops per 10,000 movements. The absolute target is $0$.
* **Energy Efficiency (Wh/package)**: The electrical energy consumed (in Watt-hours) per sorted package, measuring the effectiveness of path planning and battery preservation.
* **Delivery Latency (seconds)**: The average duration elapsed from the moment a package is picked up at the induction/shelf station to the moment it is sorted into its destination bin.

### 2. Environment (Where the agent acts)
The operational arena of the robot includes the physical layout and external variables of the fulfillment center:
* **Physical Floor Grid**: A level concrete floor marked with 2D barcodes/QR codes, magnetic tape, or paint, delineating coordinate intersections.
* **Mobile Inventory Shelves (Pods)**: Heavy multi-level shelving units that store packages and must be lifted and moved.
* **Sorting Bins / Chutes**: Destination bins mapped to specific postal codes or carrier routes where packages must be dropped off.
* **Other Autonomous Mobile Robots (AMRs)**: Dozens or hundreds of similar agents traversing the grid simultaneously.
* **Human Workers (Pickers & Packers)**: Operators working at designated stations or occasionally entering the robotic grid for maintenance or emergency cleanup.
* **Charging Stations / Docks**: Wall-mounted charging terminals where robots autonomously park to recharge their batteries.
* **Variable External Conditions**: Static pillars, floor debris, variable wireless network (Wi-Fi/5G) latency, and changing ambient light (causing lens glare or shadows).

### 3. Actuators (Tools used to change the world)
The robot manipulates its environment and changes its internal state using the following mechanisms:
* **Differential Dual-Drive Motors**: Independently driven left and right wheel motors that control linear velocity, acceleration, and steering (enabling zero-radius turns).
* **Hydraulic/Ball-Screw Lift Mechanism**: A heavy-duty vertical lift spindle located at the center of the robot, used to raise and lower inventory pods.
* **Tilting Sorter Tray / Conveyor Belt**: An active sorting mechanism mounted on top of the robot to push or slide the package off the tray into sorting chutes.
* **LED Status Indicators**: Multi-colored light bands (RGB) to indicate the robot's current state (e.g., green for normal operation, flashing orange for decelerating, red for emergency stop/fault) to human observers.
* **Audible Safety Alarm / Speaker**: Emits warning sounds or voice alerts when navigating near human workers or encountering blockages.

### 4. Sensors (Inputs used to perceive state)
The robot gathers raw data using a robust, multi-modal sensor suite:
* **High-Resolution Navigation RGB Cameras**: Downward-facing cameras to read floor QR codes for absolute positioning, and forward-facing cameras to detect obstacles and package colors.
* **Barcode / Barcode-matrix Scanner**: High-speed optical scanners to read package labels (identifying item IDs and destinations).
* **360-Degree LiDAR Proximity Array**: Laser-ranging sensors that scan the horizontal plane around the robot to detect obstacles, measure distance, and construct local maps.
* **Wheel Odometry Encoders**: Optical encoders on the drive motor shafts that measure wheel rotations, enabling dead-reckoning relative positioning.
* **6-Axis Inertial Measurement Unit (IMU)**: Gyroscopes and accelerometers that measure angular velocity and linear acceleration to detect wheel slippage, tilts, or collisions.
* **RFID Floor Marker Reader**: Radio-frequency identification sensors to cross-reference position coordinates embedded in the floor.
* **Battery Management System (BMS) Sensors**: Sensors measuring voltage, current draw, and cell temperature to assess State of Charge (SoC) and battery health.

---

## Task 2: Environment Classification

The task environment of the Automated Warehouse Sorting Robot is classified across six standard dimensions:

| Dimension | Classification | Justification |
| :--- | :--- | :--- |
| **Observability** | **Partially Observable** | The robot's physical sensors (LiDAR, cameras) have a limited line-of-sight and range, meaning it cannot detect obstacles behind solid metal shelves or access other robots' internal battery and status logs directly without network queries. |
| **Agents** | **Multi-agent** | The warehouse floor operates multiple autonomous mobile robots (AMRs) that share paths and must coordinate at intersections, alongside human workers who move independently. |
| **Determinism** | **Stochastic** | Robot wheel slippage, variable payload weights, human movement patterns, and wireless communication latencies introduce non-deterministic elements into the agent's action outcomes. |
| **Episodicity** | **Sequential** | Each path choice, battery discharge action, or sorting speed decision directly affects the robot's future states, including battery life, travel times, grid congestion, and future path viability. |
| **Dynamics** | **Dynamic** | The environment changes continuously while the robot is calculating its trajectory—other robots are moving, new packages are spawned, and human workers cross aisles. |
| **Continuity** | **Continuous** | The physical variables of the environment, such as the robot's speed, steering angle, acceleration, coordinates, and LiDAR distance ranges, are continuous rather than discrete. |

---

## Task 3: Critical Analysis

### 1. Greatest Technical Challenge
Among the six dimensions, the combination of the **Multi-agent** and **Dynamic** dimensions poses the greatest technical challenge for an AI engineer. 
In a dense warehouse with hundreds of active robots, path planning cannot be treated as a static, single-agent problem. Standard routing algorithms (like static A*) fail because coordinate cells dynamically lock and unlock as other agents move. 
If robots plan paths independently, they inevitably run into **deadlocks** (where two or more robots block each other in a narrow aisle) or **congestions** (forming bottleneck queues around sorting chutes). 
Solving this requires implementing complex, real-time coordination algorithms such as *Conflict-Based Search (CBS)* or *Windowed Hierarchical Cooperative A** in a decentralized manner, allowing robots to negotiate right-of-way and resolve coordinate conflicts dynamically within milliseconds while accounting for human workers whose movements are stochastic and unpredictable.

### 2. Proposed Utility Function
To manage the fundamental trade-off between sorting speed, operational safety, and resource preservation, we propose the following multi-attribute utility function:

$$U(a) = w_1 \cdot \text{Throughput}(a) - w_2 \cdot \text{SafetyRisk}(a) - w_3 \cdot \text{EnergyCost}(a)$$

Where:
* $\text{Throughput}(a) \in [0, 1]$ represents the normalized speed and sorting rate resulting from action $a$.
* $\text{SafetyRisk}(a) \in [0, 1]$ measures the probability of a collision or near-miss associated with action $a$ (distance to nearest obstacle/human).
* $\text{EnergyCost}(a) \in [0, 1]$ represents the normalized electrical energy consumed by action $a$ (acceleration profiles, weight carried).
* $w_1, w_2, w_3 \ge 0$ are weights representing the robot's priorities, initialized at $w_1 = 0.5$, $w_2 = 0.4$, and $w_3 = 0.1$.

#### Behavioral Change Under Doubled Safety Weight ($w_2 \to 0.8$):
If the safety weight $w_2$ is doubled from $0.4$ to $0.8$, the robot’s decision-making algorithm will shift from an aggressive, efficiency-first behavior to an **extremely defensive and cautious navigation profile**:
1. **Velocity and Acceleration Reductions**: The robot will reduce its maximum speed and deceleration times. It will prioritize slow, stable movements over high-speed dashes.
2. **Larger Safety Buffers**: The robot will expand its "clearance boundary" (the buffer distance kept from obstacles, walls, and other agents) from a minimum of 0.5 meters to 1.5 meters.
3. **Conservative Path Selection**: At intersections or near busy picking stations, the robot will choose longer, empty perimeter routes to avoid dynamic agents, rather than taking the shortest path through congested, high-density aisles.
4. **Early Yielding**: The robot will stop and yield right-of-way much earlier when detecting oncoming robots or humans, waiting for the intersection to be completely clear before proceeding, which reduces throughput but drives physical risk to near-zero.

---

## Task 4: Structured Representation

The following structured representation stores the PEAS specifications and environment classifications in a machine-readable JSON format, adhering to the requested schema:

```json
{
  "system_name": "Automated Warehouse Sorting Robot",
  "peas": {
    "performance_measures": [
      "sorting_throughput_packages_per_hour",
      "sorting_accuracy_percentage",
      "safety_collision_rate_per_10k_moves",
      "energy_efficiency_watt_hours_per_package",
      "average_delivery_latency_seconds"
    ],
    "environment": "Structured warehouse floor with a grid layout, dynamic obstacles (human pickers, other sorting robots), charging docks, item shelves, and target category sorting bins.",
    "actuators": [
      "differential_drive_motors",
      "hydraulic_shelf_lifter",
      "tilting_conveyor_sorter",
      "led_status_indicators",
      "audible_safety_alarm"
    ],
    "sensors": [
      "high_resolution_navigation_rgb_camera",
      "barcode_and_qr_code_scanner",
      "360_degree_lidar_proximity_array",
      "wheel_odometry_encoders",
      "6_axis_imu_accelerometer_gyro",
      "rfid_floor_marker_reader",
      "battery_management_system_sensors"
    ]
  },
  "environment_classification": {
    "observability": {
      "choice": "Partially Observable",
      "justification": "The robot's physical sensors (LiDAR, cameras) have a limited line-of-sight and range, meaning it cannot detect obstacles behind solid metal shelves or access other robots' internal battery and status logs directly without network queries."
    },
    "agents": {
      "choice": "Multi-agent",
      "justification": "The warehouse floor operates multiple autonomous mobile robots (AMRs) that share paths and must coordinate at intersections, alongside human workers who move independently."
    },
    "determinism": {
      "choice": "Stochastic",
      "justification": "Robot wheel slippage, variable payload weights, human movement patterns, and wireless communication latencies introduce non-deterministic elements into the agent's action outcomes."
    },
    "episodicity": {
      "choice": "Sequential",
      "justification": "Each path choice, battery discharge action, or sorting speed decision directly affects the robot's future states, including battery life, travel times, grid congestion, and future path viability."
    },
    "dynamics": {
      "choice": "Dynamic",
      "justification": "The environment changes continuously while the robot is calculating its trajectory—other robots are moving, new packages are spawned, and human workers cross aisles."
    },
    "continuity": {
      "choice": "Continuous",
      "justification": "The physical variables of the environment, such as the robot's speed, steering angle, acceleration, coordinates, and LiDAR distance ranges, are continuous rather than discrete."
    }
  },
  "utility_function": "U(action) = 0.5 * Throughput(action) - 0.4 * SafetyRisk(action) - 0.1 * EnergyCost(action)"
}
```
