⏱ 15 min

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
> ros2 run ohm_icp icp_node.py --ros-args -p task:=1
> ```
>
> then:
>
> ```bash
> ros2 run ohm_icp icp_node.py --ros-args -p d_max:=1.0
> ```

The new scan sees things the old one did not: the side of a rack that came into view, a wall that was out of range. Step 1 still finds a closest point for each of them, a wrong pair. Wrong pairs pull the result off. In (4.3) of the script every pair has a weight $`\omega_{i,j}`$, 1 or 0. Give the weight 0 to every pair farther apart than `d_max`.

> ✏️ **STUDENT 1.7** &nbsp; 📄 [`student/icp.py`, lines 160–162](https://github.com/christianpfitzner/ohm_icp/blob/master/student/icp.py#L160-L162) &nbsp; 💡 `python3 hint.py 1.7`
>
> **where** `icp.py`, `pairs_kept(distance, d_max)`
>
> **given** `distance`, the distance of every pair, a numpy array; `d_max` $`> 0`$ (0 is handled above your block)
>
> **write** the weights $`\omega`$ of (4.3) as an array of `True`/`False`: `True` for every pair whose distance is at most `d_max`. One comparison, no loop
>
> **test** `python3 check.py 1.7`
>
> <details><summary>Placeholder 1.7 in <code>student/icp.py</code></summary>
>
> ```python
> # True for every pair whose distance is at most d_max: one comparison of the whole array
> # TODO STUDENT 1.7
> raise NotImplementedError("STUDENT 1.7")
> ```
>
> </details>

First the room of [section 4](4-Task-1-two-scans-of-a-room-without-the-simulator) again, in terminal 3: `python3 student/synthetic.py --d-max 0.3`, then with 1.0. Fill in [table 2](4-Task-1-two-scans-of-a-room-without-the-simulator). Watch the pairs of the far wall.

Then the loop. The default of the node is `d_max` = 0.3 m. Run one lap with it, then one with 1.0 m. Fill in table 5 (the row 0 is from [table 4](6-Task-1-ICP-in-the-loop)).

**Table 5:** One lap, ICP alone, three values of `d_max`. Fill in.

| `d_max` in m | driven in m | turned in ° | error in m | error in ° |
|---|---|---|---|---|
| 0 (all pairs) |   |   |   |   |
| 0.3 |   |   |   |   |
| 1.0 |   |   |   |   |

- Why does 1.0 m help less than 0.3 m, in the room and on the loop?
- The robot moved 0.6 m between the two scans of the room, 25 cm between two matches on a straight. What would happen with `d_max` = 0.1 m? Try it on the room.
- With `--d-max 0.3`, try the large motions of [section 4](4-Task-1-two-scans-of-a-room-without-the-simulator) again (`--deg 90`, `--x 1.5`). What does `d_max` need from the start of ICP?

> **👁 What you should see**
>
> <img src="images/run_alone.png" alt="run_alone">
>
> `d_max:=0.3`; the first lap after the start of the node: white the truth, blue the odometry, red ICP. Terminal 1, the monitor (the numbers change from run to run, the ms with the computer):
>
> ```text
> t   10.1 s | driven: truth   4.5 m, odom   4.7 m, ICP   4.0 m | turned: truth   88, odom   92, ICP   89 deg | error: odom 0.11 m  3.1 deg, ICP 0.49 m  0.7 deg
> t   20.1 s | driven: truth   9.4 m, odom   9.7 m, ICP   8.9 m | turned: truth  180, odom  187, ICP  180 deg | error: odom 0.18 m  5.4 deg, ICP 0.41 m  2.1 deg
> t   30.1 s | driven: truth  14.2 m, odom  14.7 m, ICP  13.6 m | turned: truth  270, odom  281, ICP  269 deg | error: odom 0.50 m  8.3 deg, ICP 0.31 m  2.8 deg
> t   40.1 s | driven: truth  19.1 m, odom  19.7 m, ICP  17.9 m | turned: truth  360, odom  375, ICP  359 deg | error: odom 0.45 m 11.1 deg, ICP 0.96 m  4.4 deg
> lap 1 (19 m): odom 0.45 m 10.9 deg | ICP 1.04 m  4.4 deg | 81 matches, 28 iterations and 88 ms per match
> ```

> **✅ Checkpoint**
>
> `python3 check.py 1` passes. With `d_max` = 0.3 m ICP alone is better than the odometry in heading by more than a factor two. In position it is not better: its path is still too short.
