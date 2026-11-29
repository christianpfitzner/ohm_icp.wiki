⏱ 10 min

> **▶ Running**
>
> terminal 1:
>
> ```bash
> ros2 launch ohm_icp icp.launch.py
> ```
>
> terminal 2:
>
> ```bash
> ros2 run ohm_icp icp_node.py --ros-args (nothing yet)
> ```

From now on the scans come from the simulator, 20 times a second, as messages of ROS. Start it (terminal 1). Before your node turns them into points, look at one. In terminal 3:

```bash
ros2 topic hz /muster/scan
```

```bash
ros2 topic echo --once /muster/scan
```

```bash
ros2 interface show sensor_msgs/msg/LaserScan
```

`echo` prints a long list of `ranges`. Add `--field angle_increment` (or another field) to see one field only. Fill in table 3.

**Table 3:** The laser scanner. Fill in.

|  | `/muster/scan` |
|---|---|
| message type |   |
| scans per second |   |
| frame of the points (`header.frame_id`) |   |
| `angle_min`, `angle_increment` (in degrees) |   |
| number of beams |   |
| `range_min`, `range_max` |   |
| the range of a beam that hits nothing |   |

- Beam 0 points forward ($`x`$ of the robot). In which direction does beam 90 point?
- `ros2 topic echo --once /muster/scan --field ranges`: which beams read `range_max`? In which directions does the robot see no wall within 8 m?

> **✅ Checkpoint**
>
> A beam that hits nothing is not missing: it reads `range_max`. It is no point of a wall, and your code has to drop it.
