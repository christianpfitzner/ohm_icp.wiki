⏱ 20 min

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
> ros2 run ohm_icp icp_node.py --ros-args -p task:=1 -p d_max:=0
> ```

Now the scans of the robot. The node keeps the last matched scan as the model $`M`$. Every tenth scan (twice a second) becomes the data $`D`$: ICP maps it onto the model, the result $`{\mathbf{T}}`$ is the motion of the robot in between. Then the new scan is the model for the next match.

> ✏️ **STUDENT 1.1** &nbsp; 📄 [`student/scan_odometry.py`, lines 33–37](https://github.com/christianpfitzner/ohm_icp/blob/master/student/scan_odometry.py#L33-L37) &nbsp; 💡 `python3 hint.py 1.1`
>
> **where** `scan_odometry.py`, `scan_to_points(msg)`
>
> **given** `msg`, one `LaserScan`; `ranges` $`= r_i`$ and `angles` $`= \alpha_i =`$ `angle_min` $`+\, i \cdot{}`$ `angle_increment` as numpy arrays
>
> **write** `points`, $`N \times 2`$: $`(r_i \cos\alpha_i,\ r_i \sin\alpha_i)`$ of every beam with an echo. Drop every beam without one ([table 3](5-Task-1-the-scan-as-a-message)) and every one below `range_min`
>
> **test** `python3 check.py 1.1`
>
> <details><summary>Placeholder 1.1 in <code>student/scan_odometry.py</code></summary>
>
> ```python
> # keep the beams with an echo: a range above range_min and below range_max (a beam without echo comes
> # back as range_max); then x = r cos(angle), y = r sin(angle) of the kept beams, one point per row
> # TODO STUDENT 1.1
> raise NotImplementedError("STUDENT 1.1")
> return points
> ```
>
> </details>

$`{\mathbf{T}}`$ maps the new scan onto the old one: it is the pose of the robot now, in the frame of the robot at the old scan. The pose at the old scan maps that frame into the hall.

> ✏️ **STUDENT 1.6** &nbsp; 📄 [`student/scan_odometry.py`, lines 51–53](https://github.com/christianpfitzner/ohm_icp/blob/master/student/scan_odometry.py#L51-L53) &nbsp; 💡 `python3 hint.py 1.6`
>
> **where** `scan_odometry.py`, `next_pose(pose, T)`
>
> **given** `pose`, the pose at the old scan (frame of the robot there $`\to`$ `map`); `T`, the match (frame of the robot now $`\to`$ frame of the robot at the old scan); both $`3\times3`$
>
> **write** the pose at the new scan, frame of the robot now $`\to`$ `map`: one product
>
> **test** `python3 check.py 1.6`
>
> <details><summary>Placeholder 1.6 in <code>student/scan_odometry.py</code></summary>
>
> ```python
> # from the previous frame into the world, after T from the new frame into the previous one
> # TODO STUDENT 1.6
> raise NotImplementedError("STUDENT 1.6")
> ```
>
> </details>

Start the node. It starts where the odometry is. Watch RViz: grey the model, amber the new scan where ICP starts, red the new scan where ICP put it, light blue the pairs. Light grey grows the map of your ICP: every matched scan, put where your ICP says the robot was. It is all you see of the hall. Let the robot drive one full lap ($`\approx 40`$ s) and take the line `lap 1` of the monitor. Fill in table 4.

**Table 4:** One lap, ICP alone with `d_max:=0`. Fill in.

|  | driven in m | turned in ° | error in m | error in ° |
|---|---|---|---|---|
| truth |   | 360 | — | — |
| odometry |   |   |   |   |
| ICP |   |   |   |   |

- Which of the two is better in heading? Which one in distance?
- In RViz, watch the pairs while the robot passes a rack. Do all of them connect the same wall?
- The map of your ICP after one lap and after a second one: where do the walls come out twice?

> **👁 What you should see**
>
> <img src="images/run_dmax0.png" alt="run_dmax0">
>
> `d_max:=0`; the first lap after the start of the node: white the truth, blue the odometry, red ICP. Terminal 1, the monitor (the numbers change from run to run, the ms with the computer):
>
> ```text
> t   10.1 s | driven: truth   4.5 m, odom   4.7 m, ICP   3.7 m | turned: truth   88, odom   92, ICP   88 deg | error: odom 0.11 m  3.1 deg, ICP 0.91 m 10.0 deg
> t   20.1 s | driven: truth   9.4 m, odom   9.7 m, ICP   8.6 m | turned: truth  180, odom  187, ICP  182 deg | error: odom 0.18 m  5.4 deg, ICP 0.21 m  8.7 deg
> t   30.1 s | driven: truth  14.2 m, odom  14.7 m, ICP  13.4 m | turned: truth  270, odom  281, ICP  278 deg | error: odom 0.50 m  8.3 deg, ICP 0.70 m 13.5 deg
> t   40.1 s | driven: truth  19.1 m, odom  19.7 m, ICP  17.7 m | turned: truth  360, odom  375, ICP  367 deg | error: odom 0.45 m 11.1 deg, ICP 1.51 m 17.2 deg
> lap 1 (19 m): odom 0.45 m 10.9 deg | ICP 1.59 m 17.3 deg | 81 matches, 22 iterations and 74 ms per match
> ```

> **✅ Checkpoint**
>
> The ICP path has about the right shape, but it is too short, and its heading is no better than the one of the odometry. The next task finds out why.
