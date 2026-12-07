[Handout as PDF](https://github.com/christianpfitzner/ohm_icp/blob/master/docs/icp.pdf)

**Intelligent Robotics (ASY2) · Lab 4**

# ICP

*How far did the robot go? Scan matching, alone and with odometry, and a map*

|  |  |  |  |
|---|---|---|---|
| ⏱ Duration | 180 minutes | 👥 Work in | pairs |
| 📖 Script | Cycle 4, sections 4.1, 4.2, 4.5 | 📂 Files | `ohm_icp/student/` |

## 1 Overview

A robot drives a loop in a hall, lap after lap: 19 m and 360 °

per lap at 0.5 m/s, about 40 s. A driver node steers it. The simulator runs without its window: you see the hall only through the scans of the robot. Your node finds out how the robot moved, from two sensors:

- **Laser scanner**: 20 scans per second, 360 beams, up to 8 m. Each range scatters by 1.5 cm.
- **Odometry**: 50 messages per second from the wheels. Its wheel constants are a little wrong: every path is 3 % too long, every turn 3 % too large.

Two scans taken a moment apart see the same racks and walls, a little shifted and turned. The transform that maps the new scan onto the old one is the motion of the robot in between; ICP finds it. Chained, these motions give the pose of the robot: odometry from the laser.

- **Task 1**: ICP alone, after Besl and McKay. Each match starts at the identity, as if the robot had not moved. First on made-up point sets and two made-up scans of a room, without ROS; then on the scans of the robot.
- **Task 2**: ICP with the odometry: each match starts where the odometry says the robot went.
- **Task 3**: a map. You drive the robot through the hall yourself; `slam_toolbox`, the SLAM package of ROS, builds an occupancy grid of the hall and corrects the odometry.
- **Extra task**: point-to-line ICP, if time is left.

**Table 1:** Schedule.

| min | task | done when |
|---|---|---|
| 0–40 | [section 3.1](3-Task-1-ICP-alone#31-icp-on-two-point-sets) ICP on two point sets | `python3 check.py 1`: 1.1 to 1.4 pass |
| 40–55 | [section 3.2](3-Task-1-ICP-alone#32-two-scans-of-a-room-without-the-simulator) Two scans of a room, no simulator | row 0 of [table 2](3-Task-1-ICP-alone#32-two-scans-of-a-room-without-the-simulator) |
| 55–65 | [section 3.3](3-Task-1-ICP-alone#33-the-scan-as-a-message) The scan as a message | [table 3](3-Task-1-ICP-alone#33-the-scan-as-a-message) is filled in |
| 65–85 | [section 3.4](3-Task-1-ICP-alone#34-icp-in-the-loop) ICP in the loop | [table 4](3-Task-1-ICP-alone#34-icp-in-the-loop) is filled in |
| 85–100 | [section 3.5](3-Task-1-ICP-alone#35-pairs-that-do-not-belong) Pairs that do not belong | [table 2](3-Task-1-ICP-alone#32-two-scans-of-a-room-without-the-simulator) and [table 5](3-Task-1-ICP-alone#35-pairs-that-do-not-belong) are filled in |
| 100–120 | [section 4](4-Task-2-ICP-with-odometry) ICP with odometry | [table 6](4-Task-2-ICP-with-odometry) is filled in |
| 120–130 | break |   |
| 130–180 | [section 5](5-Task-3-a-map-with-slam_toolbox) A map with `slam_toolbox` | the map is saved, [table 7](5-Task-3-a-map-with-slam_toolbox#52-mapping) is filled in |
|   | [section 6](6-Extra-task-point-to-line) Extra task: point-to-line | if time is left |

**Notation** as in the script. In the code the names are short:

| script | code |  |
|---|---|---|
| $`M = \{{\mathbf{m}}_i\}`$, $`D = \{{\mathbf{d}}_j\}`$ | `M`, `D` | model (older scan), data (newer scan), a point per row |
| $`{\mathbf{c}}_m`$, $`{\mathbf{c}}_d`$ | `c_m`, `c_d` | the centroids |
| $`M'`$, $`D'`$ | `Mc`, `Dc` | both sets shifted by their centroid |
| $`\phi`$, $`{\mathbf{t}}`$, $`{\mathbf{T}}`$ | `phi`, `t`, `T` | rotation, translation, the $`3\times3`$ transform |
| $`\omega_{i,j}`$ | `pairs_kept` | the weight of a pair, 1 or 0 |
| $`\epsilon`$ | `eps` | the stop: the error changed by less than this |

Everything is in metres and radians. A pose is a $`3\times3`$ transform as $`{\mathbf{T}}`$: it maps a point from the frame of the robot into the hall (`map`). [fig. 1](#1-overview) shows the nodes of the lab.

<img src="images/nodegraph.png" alt="nodegraph">

*Figure 1: The nodes and topics of the lab. Red: your node. Grey: given.*
