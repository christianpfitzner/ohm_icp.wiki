⏱ 50 min

Your ICP chains scan to scan. Each link adds a small error, and nothing ever takes it back. A SLAM system keeps the old scans, matches the new ones against them, notices when the robot is back in a known place, and builds a map. In this task you drive the robot through the hall yourself, and `slam_toolbox`, the standard SLAM package of ROS 2, maps it.

## 9.1 Theory: the occupancy grid

⏱ 10 min

> **📖 Lecture script, section 4.2, occupancy grid mapping**
>
> The map is a grid of cells $`m_i`$, each free or occupied. With known poses $`{\mathbf{x}}_{1:t}`$ each cell keeps its own probability $`p(m_i \mid {\mathbf{z}}_{1:t}, {\mathbf{x}}_{1:t})`$, stored as log-odds:
>
> ```math
> l_i = \log \frac{p(m_i)}{1 - p(m_i)} , \qquad p(m_i) = 1 - \frac{1}{1 + e^{\,l_i}} . \qquad\qquad (4.19)
> ```
>
> Each scan adds to it:
>
> ```math
> l_{t,i} = l_{t-1,i} + \ell(m_i \mid {\mathbf{z}}_t, {\mathbf{x}}_t) - l_0 , \qquad l_0 = 0 \ (p = 0.5,\ \text{unknown}). \qquad\qquad (4.20)
> ```
>
> $`\ell`$ is the inverse sensor model. A beam that measures the distance $`d`$ adds $`l_\text{free} < 0`$ to every cell it crosses before $`d`$, $`l_\text{occ} > 0`$ to the cell at $`d`$ (the hit), and nothing to the cells behind the hit.

> **📖 Lecture script, section 4.5, graph-based SLAM**
>
> The nodes of a graph are poses of the robot, the edges are constraints between two of them: from the odometry and from scan matching. An edge to a place seen long before is a *loop closure*. SLAM finds the poses that fit all edges best, $`{\mathbf{x}}^* = \operatorname{argmin}_{{\mathbf{x}}} \sum_{(i,j)} {\mathbf{e}}_{ij}{^{\mathsf{T}}} \boldsymbol\Omega_{ij} {\mathbf{e}}_{ij}`$ (4.23).

`slam_toolbox` is graph-based SLAM. Every 0.2 m or 9 °

of travel a scan becomes a node. Scan matching, like your ICP from the odometry in task 2, gives the edges. Back at a known place it adds a loop closure. With the optimised poses it builds the occupancy grid of 5 cm cells, (4.20), and publishes it on `/map` (`nav_msgs/msg/OccupancyGrid`). Its pose of the robot is a transform: it publishes `map` $`\to`$ `muster/odom`, the correction of the odometry ([fig. 3](#91-theory-the-occupancy-grid)).

<img src="images/inline1.png" alt="figure">

*Figure 3: The frames of task 3. `map` $`\to`$ `muster/base_link` is the pose of `slam_toolbox`: its correction times the odometry.*

> **❓ Questions on the theory, before you code**
>
> 1. A cell is crossed by three beams and hit by two, with $`l_\text{free} = -0.4`$ and $`l_\text{occ} = 0.85`$. Its log-odds and its probability of being occupied?
> 2. Why do the cells behind a hit stay as they are? What will the map show inside a rack?
> 3. `ros2 interface show nav_msgs/msg/OccupancyGrid`: which number in `data` is an unknown cell, a free one, an occupied one? Which entry of `data` is the cell in column $`i`$, row $`j`$?

## 9.2 Mapping

⏱ 40 min

> **▶ Running**
>
> terminal 1:
>
> ```bash
> ros2 launch ohm_icp slam.launch.py
> ```
>
> terminal 2:
>
> ```bash
> ros2 launch slam_toolbox online_async_launch.py slam_params_file:=config/slam_toolbox.yaml
>     use_sim_time:=true
> ```
>
> terminal 3:
>
> ```bash
> ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r
>     cmd_vel:=/muster/cmd_vel
> ```
>
> terminal 4: the commands below

The simulator starts as before, but the driver does not: the robot waits for you. The simulator leaves the frame `map` to `slam_toolbox`. Its own coordinates of the hall are now called `hall`.

1. Terminal 1 only. RViz complains that the fixed frame `map` does not exist. In terminal 4:

   ```bash
   ros2 run tf2_tools view_frames
   ```

   It listens 5 s and writes the tree of frames to `frames_<date>.pdf`. Which frames are there? Then `ros2 topic info /tf --verbose`: which node publishes them?
2. Open `config/slam_toolbox.yaml`. Which frames and which topic does it name? Start terminal 2 in the folder `ohm_icp`, where this file is. The map appears in RViz. Run `view_frames` and `ros2 topic info /tf --verbose` again: what is new, and who publishes it?
3. Start terminal 3. It reads the keys while it has the focus: `i` forward, `,` back, `j` and `l` turn, `J` and `L` (with shift) sideways, `k` stop. It starts at 0.5 m/s and 1 rad/s; `z` makes both slower. You see the hall only as the map grows: drive around the racks you find, everywhere the map is still empty, and back to the start. Watch grey cells turn white and black. Do not drive into a rack: the robot stops, but its wheels turn on, and the odometry counts on.
4. Terminal 1 prints every 10 s the error of the odometry and of `slam_toolbox` against the truth, from the start of `slam_toolbox` on, and `map` $`\to`$ `muster/odom`. After 40 m or more, fill in the upper half of [table 7](#92-mapping).
5. The map itself:

   ```bash
   ros2 topic echo --once /map --field info
   ```

   ```bash
   ros2 topic hz /map
   ```
6. Save the map, in terminal 4:

   ```bash
   ros2 run nav2_map_server map_saver_cli -f hall_map --ros-args -p use_sim_time:=true
   ```

   It writes `hall_map.pgm`, an image, and `hall_map.yaml`, its resolution, origin and thresholds. Open both (`eog hall_map.pgm`, any editor).

**Table 7:** Your drive with `slam_toolbox`. Fill in.

| `map` $`\to`$ `muster/odom`: $`x`$, $`y`$ in m, angle in ° |  |
|---|---|
| `/map`: resolution, width $`\times`$ height in cells |   |
| the same in m; `origin` |   |
| maps per second on `/map` |   |

- The odometry is off by 1 or 2 m, but the translation of `map` $`\to`$ `muster/odom` is several metres. Why? (Hint: around which point does the angle of this transform turn the odometry?)
- The error of the odometry grows with every metre. Why does the one of `slam_toolbox` not?
- Now the hall as it is, [fig. 4](#92-mapping). Compare it with `hall_map.pgm`. Which parts are grey, and why? Where did the robot of tasks 1 and 2 drive?
- `hall_map.yaml` has two thresholds, `occupied_thresh` and `free_thresh`: a cell above the first is black, below the second white. Which log-odds (4.19) are these?
- What does `slam_toolbox` do that your ICP of task 2 does not?

<img src="images/hall.png" alt="hall">

*Figure 4: The hall `production` of the simulator from above, 20 m $`\times`$ 12 m. Dark: walls and racks. Red: the loop of tasks 1 and 2, counter-clockwise around the lower middle rack.*

> **👁 What you should see**
>
> <img src="images/slam_map.png" alt="slam_map.png">
>
> `hall_map.pgm` after three laps of the loop (driven by the driver for this picture: `slam.launch.py drive:=true`). White free, black occupied, grey unknown. Terminal 1, the monitor (the numbers depend on how you drive):
>
> ```text
> t   37.8 s | driven  13.9 m | error: odom 0.56 m  9.6 deg, slam_toolbox 0.01 m  1.1 deg | map -> odom (-0.51, 1.58) m -8.5 deg
> t   67.8 s | driven  28.1 m | error: odom 0.95 m 15.9 deg, slam_toolbox 0.03 m  0.8 deg | map -> odom (-0.80, 3.07) m -16.7 deg
> t   97.8 s | driven  42.1 m | error: odom 1.47 m 24.4 deg, slam_toolbox 0.01 m  0.7 deg | map -> odom (-0.99, 4.50) m -25.1 deg
> t  127.8 s | driven  56.1 m | error: odom 1.42 m 32.8 deg, slam_toolbox 0.02 m  0.7 deg | map -> odom (-0.91, 6.00) m -33.5 deg
> ```

> **✅ Checkpoint**
>
> `hall_map.pgm` is saved and [table 7](#92-mapping) is filled in. Who publishes `map` $`\to`$ `muster/odom`, and what does it say? Why does the error of `slam_toolbox` stay at a few centimetres?
