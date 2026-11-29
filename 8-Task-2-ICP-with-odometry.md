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
> ros2 run ohm_icp icp_node.py --ros-args -p task:=1 -p every:=20
> ```
>
> then:
>
> ```bash
> ros2 run ohm_icp icp_node.py --ros-args -p task:=2 -p every:=20
> ```

ICP alone starts every match at the identity, as if the robot had not moved. The odometry knows better: it measured how far the robot went and how much it turned. Start ICP there. The odometry gives two poses in its own frame, $`{\mathbf{T}}_\text{before}`$ at the old scan and $`{\mathbf{T}}_\text{now}`$. The motion in between, in the frame of the robot at the old scan:

```math
{\mathbf{T}}_0 = {\mathbf{T}}_\text{before}^{-1}\, {\mathbf{T}}_\text{now} .
```

`icp(M, D, T_init)` moves $`D`$ by $`{\mathbf{T}}_0`$ first and starts the product with it. The rest of ICP stays as it is.

> ✏️ **STUDENT 2.1** &nbsp; 📄 [`student/scan_odometry.py`, lines 67–70](https://github.com/christianpfitzner/ohm_icp/blob/master/student/scan_odometry.py#L67-L70) &nbsp; 💡 `python3 hint.py 2.1`
>
> **where** `scan_odometry.py`, `odom_guess(odom_prev, odom_now)`
>
> **given** `a`, `b`: the poses of the two `nav_msgs/msg/Odometry` (`a.position.x`, `a.orientation`, …); `se2(x, y, phi)` and `yaw(q)` (heading of a quaternion)
>
> **write** $`{\mathbf{T}}_\text{before}`$ from `a`, $`{\mathbf{T}}_\text{now}`$ from `b`, and $`{\mathbf{T}}_0`$ of the equation above, returned
>
> **test** `python3 check.py 2.1`
>
> <details><summary>Placeholder 2.1 in <code>student/scan_odometry.py</code></summary>
>
> ```python
> # each pose as a 3 x 3 transform (se2 and yaw are given); then the pose now as the odometry saw it,
> # seen from the pose before: the inverse of the one before, times the one now
> # TODO STUDENT 2.1
> raise NotImplementedError("STUDENT 2.1")
> ```
>
> </details>

First see what ICP alone does with larger steps: start task 1 with `every:=20`, one lap. That is half a metre and up to 36 °

in a corner between two matches. Then one lap with `task:=2`.

**Table 6:** One lap each. Fill in. Iterations: per match, terminal 2.

| `task`, `every`, `d_max` | driven in m | turned in ° | error in m | error in ° | iterations |
|---|---|---|---|---|---|
| 1, 20, 0.3 |   |   |   |   |   |
| 2, 20, 0.3 |   |   |   |   |   |

<img src="images/match.png" alt="match">

*Figure 2: One match 20 scans apart in a corner, in the frame of the robot at the old scan (white dot). Grey the model, amber the new scan where ICP starts, red where ICP put it. Left, task 1, from the identity: 0.5 m off. Right, task 2, from the odometry: 1 cm off.*

- Task 1 with `every` = 20: look at the first match after a corner in RViz (fig. 2, left). Why does ICP fall into the wrong minimum? What does `d_max` do to the right pairs, which are now more than 0.3 m apart?
- Task 2 with `every` = 20 works (fig. 2, right). Why? Why does ICP need fewer iterations?
- The odometry drives 3 % too far. ICP starts from it. Does the ICP path come out 3 % too long?
- Which sensor knows the distance well, which the heading?

> **👁 What you should see**
>
> <img src="images/run_odom.png" alt="run_odom">
>
> `task:=2 every:=20`; the first lap after the start of the node: white the truth, blue the odometry, red ICP. Terminal 1, the monitor (the numbers change from run to run, the ms with the computer):
>
> ```text
> t   10.1 s | driven: truth   4.5 m, odom   4.7 m, ICP   4.5 m | turned: truth   88, odom   92, ICP   89 deg | error: odom 0.11 m  3.1 deg, ICP 0.00 m  0.0 deg
> t   20.1 s | driven: truth   9.4 m, odom   9.7 m, ICP   9.4 m | turned: truth  180, odom  186, ICP  181 deg | error: odom 0.18 m  5.4 deg, ICP 0.04 m  0.2 deg
> t   30.1 s | driven: truth  14.2 m, odom  14.7 m, ICP  14.3 m | turned: truth  270, odom  279, ICP  271 deg | error: odom 0.50 m  8.3 deg, ICP 0.09 m  0.0 deg
> t   40.1 s | driven: truth  19.1 m, odom  19.7 m, ICP  19.2 m | turned: truth  360, odom  372, ICP  361 deg | error: odom 0.45 m 11.1 deg, ICP 0.06 m  0.4 deg
> lap 1 (19 m): odom 0.46 m 10.9 deg | ICP 0.07 m  0.5 deg | 41 matches, 10 iterations and 31 ms per match
> ```

> **✅ Checkpoint**
>
> `python3 check.py 2` passes. After one lap ICP with odometry is more than five times better than the odometry, in position and in heading. Show the plots of `plot_run.py` for task 1 and task 2.
