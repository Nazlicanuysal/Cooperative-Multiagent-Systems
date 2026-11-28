Markdown

# Cooperative Multi-Agent AMR Fleet Management & Safety Architecture

A cooperative multi-agent Autonomous Mobile Robot (AMR) simulation and fleet control framework built on **ROS 2 Humble**, **Gazebo**, **Nav2 (MPPI)**, distributed **CBAA** task allocation, **DRPA** deadlock resolution, and an **ISO 13850** safety bridge with **SQLite** telemetry.

Developed as part of a Mechatronics Engineering graduation project at **Kocaeli University** (supported under **TÜBİTAK 2209-B**).

---

# Cooperative Multi-Agent AMR Fleet Management & Safety Architecture

A cooperative multi-agent Autonomous Mobile Robot (AMR) simulation and fleet control framework built on **ROS 2 Humble**, **Gazebo**, **Nav2 (MPPI)**, distributed **CBAA** task allocation, **DRPA** deadlock resolution, and an **ISO 13850** safety bridge with **SQLite** telemetry.

Developed as part of a Mechatronics Engineering graduation project at **Kocaeli University** (supported under **TÜBİTAK 2209-B**).

---

## System Architecture

The system is organized into four ROS 2 packages under `src/` with clear separation between simulation/navigation, typed fleet interfaces, distributed decision-making, and safety/telemetry:

```text
                        +-----------------------+
                        |   Dispatcher Node     |  SQLite task & fleet state
                        | (TaskAnnouncement)    |
                        +-----------+-----------+
                                    |
          +-------------------------+-------------------------+
          |                                                   |
+---------v---------+                               +---------v---------+
|  amr_1 Fleet Unit |                               |  amr_2 Fleet Unit |
| • agent_card_pub  |  <-- Max-Consensus CBAA -->   | • agent_card_pub  |
| • cbaa_agent      |                               | • cbaa_agent      |
| • drpa_node       |  -- virtual_obstacles -->     | • drpa_node       |
| • Nav2 + MPPI     |  -- cmd_vel_mux -->           | • Nav2 + MPPI     |
| • stm32_bridge    |  <-- ISO 13850 / SQLite -->   | • stm32_bridge    |
+-------------------+                               +-------------------+

##Packages
Package,                            Role,                                                                            Key Components & Interfaces
rob_one,          Multi-robot Gazebo simulation & Nav2/MPPI stack,                "launch_sim.launch.py, nav2_bringup_multi.launch.py, nav2_params.yaml, twist_mux.yaml, deneme.world, nav2_multi_smoke_test.py"

amr_msgs,         Typed ROS 2 contracts for fleet coordination & safety,          "Messages: AgentCard, TaskAnnouncement, CbaaBid, DeadlockEvent, FleetEStop, MotorRuntime, TaskStatus; Services: SubmitTask, ReportTaskResult, DeadlockOverride"

fleet_manager,    Task dispatching, distributed CBAA, DRPA & SQLite persistence", "dispatcher_node.py, cbaa_core.py / cbaa_agent_node.py, drpa_core.py / drpa_node.py, agent_card_publisher.py, fleet_db.py, fleet.launch.py, fleet_e2e_test.py, drpa_e2e_test.py"

stm32_bridge,     Safety enforcement, command watchdog & runtime logging",        "bridge_core.py, bridge_node.py, bridge_safety_test.py, test_bridge_core.py"

##Key Capabilities

    Multi-Robot Nav2 & MPPI Navigation (rob_one): Namespaced simulation and navigation for amr_1 and amr_2 with shared /map localization, twist_mux velocity arbitration, and MPPIController trajectory tracking.

    Distributed CBAA Task Allocation (fleet_manager): Decentralized consensus-based bundle/auction bidding combining path cost and battery state (B_i), enforcing critical battery exclusions (B_i <= 0.15) and task state tracking in SQLite (~/.ros/amr_fleet.db).

    Conditional DRPA & Virtual Obstacles (fleet_manager): Detects progress stalls and inter-robot proximity conflicts, injecting repulsive virtual obstacle point clouds into local/global costmaps and supporting supervisor DeadlockOverride (HOLD / RELEASE).

    ISO 13850 Latched E-Stop & Watchdog (stm32_bridge): Handles local (/amr_X/e_stop) and fleet-wide (/fleet/set_estop) E-Stop sources with manual reset latch (reset_estop rejected while sources remain active), command watchdog timeout (0.5 s), velocity clamping, NaN/inf sanitization, and motor_runtime SQLite logging.

##Build & Run
1. Build Workspace
Bash

cd ~/Multiagent_Repo
colcon build --symlink-install
source install/setup.bash

2. Launch Simulation & Fleet Stack

Terminal 1 — Gazebo simulation, Nav2/MPPI, and RViz2:
Bash

cd ~/Multiagent_Repo && source install/setup.bash
ros2 launch rob_one launch_sim.launch.py

Terminal 2 — Dispatcher, CBAA agents, and DRPA nodes:
Bash

cd ~/Multiagent_Repo && source install/setup.bash
ros2 launch fleet_manager fleet.launch.py

##Verification

Unit and integration suites across the workspace:
Bash

cd ~/Multiagent_Repo && source install/setup.bash
pytest src/fleet_manager/test src/stm32_bridge/test
ros2 run rob_one nav2_multi_smoke_test
ros2 run fleet_manager fleet_e2e_test
ros2 run fleet_manager drpa_e2e_test
ros2 run stm32_bridge bridge_safety_test

-Validated test suites include:

    pytest unit suite across fleet_manager and stm32_bridge (93/93 passing)

    Multi-robot Nav2/MPPI smoke test (17/17 passing)

    Fleet & CBAA end-to-end tests (10/10, 16/16, 10/10 passing)

    DRPA corridor & deadlock end-to-end tests (22/22 passing)

    Bridge safety verification (27/27 passing)

##License

This repository is shared for academic and engineering portfolio demonstration. See package.xml files in each package for license metadata.
