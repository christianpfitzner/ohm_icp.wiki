⏱ 100 min

Every match starts at the identity, as if the robot had not moved. The node runs it with `task:=1`.

## 3.1 ICP on two point sets

⏱ 40 min

> **▶ Running**
>
> terminal 3:
>
> ```bash
> python3 check.py 1.1
> ```

First the algorithm, without ROS. In `icp.py`, `icp()` runs the four steps of the script in a loop. It is given; you write the functions it calls.

> **📖 Lecture script, section 4.1.3, ICP after Besl and McKay**
>
> 1. For each point $`{\mathbf{d}}_j \in D`$ find the closest point $`{\mathbf{m}}_i \in M`$.
> 2. From these pairs compute $`{\mathbf{R}}`$ and $`{\mathbf{t}}`$ that minimise
>
>    $`\displaystyle E({\mathbf{R}}, {\mathbf{t}}) = \frac{1}{N} \sum_{i=1}^{N} \|{\mathbf{m}}_i - ({\mathbf{R}} {\mathbf{d}}_i + {\mathbf{t}})\|^2 . \qquad\qquad (4.4)`$
> 3. Apply the transform to $`D`$.
> 4. If the error changed by less than $`\epsilon`$, stop; otherwise go to 1.
>
> Step 2 in closed form. The centroids, and both sets shifted by them:
>
> ```math
> {\mathbf{c}}_m = \frac1N \sum_{i=1}^{N} {\mathbf{m}}_i, \quad {\mathbf{c}}_d = \frac1N \sum_{i=1}^{N} {\mathbf{d}}_i, \qquad {\mathbf{m}}'_i = {\mathbf{m}}_i - {\mathbf{c}}_m, \quad {\mathbf{d}}'_i = {\mathbf{d}}_i - {\mathbf{c}}_d . \qquad\qquad (4.5--4.8)
> ```
>
> The rotation and the translation:
>
> ```math
> \begin{aligned}
> \phi &= \mathrm{atan2}\Big( \sum_{i=1}^{N} \big(y'_{m,i}\, x'_{d,i} - x'_{m,i}\, y'_{d,i}\big),\; \sum_{i=1}^{N} \big(x'_{m,i}\, x'_{d,i} + y'_{m,i}\, y'_{d,i}\big) \Big) , \qquad\qquad (4.14) \\
> {\mathbf{t}} &= {\mathbf{c}}_m - {\mathbf{R}}(\phi)\, {\mathbf{c}}_d , \qquad\qquad (4.17)
> \end{aligned}
> ```
>
> and as one transform
>
> ```math
> {\mathbf{T}} = \begin{pmatrix} \cos\phi & -\sin\phi & t_x \\ \sin\phi & \cos\phi & t_y \\ 0 & 0 & 1 \end{pmatrix} . \qquad\qquad (4.18)
> ```

> ✏️ **STUDENT 1.1** &nbsp; 📄 [`student/icp.py`, lines 48–52](https://github.com/christianpfitzner/ohm_icp/blob/master/student/icp.py#L48-L52) &nbsp; 💡 `python3 hint.py 1.1`
>
> **where** `icp.py`, `closest_points(D, M)`, step 1, brute force
>
> **given** `D` ($`N_d \times 2`$), `M` ($`N_m \times 2`$); `diff`, all differences $`{\mathbf{d}}_j - {\mathbf{m}}_i`$, an $`N_d \times N_m \times 2`$ array
>
> **write** `index`: for every row $`j`$ of `D` the row of the closest $`{\mathbf{m}}_i`$; `distance`: that distance, not squared. Both have $`N_d`$ entries
>
> **test** `python3 check.py 1.1`
>
> <details><summary>Placeholder 1.1 in <code>student/icp.py</code></summary>
>
> ```python
> # the squared distance of every d_j to every m_i (sum over the last axis of diff); then per row the
> # column of the smallest one (np.argmin) and the smallest one itself (np.min), as a distance, not squared
> # TODO STUDENT 1.1
> raise NotImplementedError("STUDENT 1.1")
> return index, distance
> ```
>
> </details>

> ✏️ **STUDENT 1.2** &nbsp; 📄 [`student/icp.py`, lines 65–67](https://github.com/christianpfitzner/ohm_icp/blob/master/student/icp.py#L65-L67) &nbsp; 💡 `python3 hint.py 1.2`
>
> **where** `icp.py`, `best_transform(M, D)`, first block
>
> **given** `M`, `D`, both $`N \times 2`$: row $`i`$ of `M` and row $`i`$ of `D` are pair $`i`$
>
> **write** `c_m` $`= {\mathbf{c}}_m`$, `c_d` $`= {\mathbf{c}}_d`$, `Mc` $`= M'`$, `Dc` $`= D'`$ of (4.5–4.8)
>
> **test** with 1.3: `python3 check.py 1.2`
>
> <details><summary>Placeholder 1.2 in <code>student/icp.py</code></summary>
>
> ```python
> # the two centroids, and both sets shifted by their own centroid (eq. 4.5 to 4.8)
> # TODO STUDENT 1.2
> raise NotImplementedError("STUDENT 1.2")
> ```
>
> </details>

> ✏️ **STUDENT 1.3** &nbsp; 📄 [`student/icp.py`, lines 68–71](https://github.com/christianpfitzner/ohm_icp/blob/master/student/icp.py#L68-L71) &nbsp; 💡 `python3 hint.py 1.3`
>
> **where** `icp.py`, `best_transform(M, D)`, second block
>
> **given** `c_m`, `c_d`, `Mc`, `Dc` from 1.2; `rotation(phi)` $`= {\mathbf{R}}(\phi)`$, $`2 \times 2`$
>
> **write** `phi` $`= \phi`$ of (4.14) with `math.atan2`, `t` $`= {\mathbf{t}}`$ of (4.17). The `return se2(...)` of (4.18) is below your lines
>
> **test** `python3 check.py 1.3`: the exercise of the script and known motions
>
> <details><summary>Placeholder 1.3 in <code>student/icp.py</code></summary>
>
> ```python
> # the angle from the two sums of eq. 4.14 with math.atan2; then the translation of eq. 4.17
> # TODO STUDENT 1.3
> raise NotImplementedError("STUDENT 1.3")
> return se2(t[0], t[1], phi)
> ```
>
> </details>

> ✏️ **STUDENT 1.4** &nbsp; 📄 [`student/icp.py`, lines 88–91](https://github.com/christianpfitzner/ohm_icp/blob/master/student/icp.py#L88-L91) &nbsp; 💡 `python3 hint.py 1.4`
>
> **where** `icp.py`, `apply_step(T_step, T, D_now)`, step 3
>
> **given** `T_step`, the transform step 2 found in this iteration; `T`, the transform of all iterations before; `D_now`, the points of $`D`$ moved by `T`; `transform(T, P)` moves every row of `P`
>
> **write** two lines: `D_now` moved by `T_step`; `T` with `T_step` added (the note below)
>
> **test** `python3 check.py 1.4`: also the whole `icp()` on a room with a box in it, moved and turned
>
> <details><summary>Placeholder 1.4 in <code>student/icp.py</code></summary>
>
> ```python
> # D_now moved by T_step; then T with T_step added, in the order of the example above
> # TODO STUDENT 1.4
> raise NotImplementedError("STUDENT 1.4")
> return T, D_now
> ```
>
> </details>

> The order of the product. ICP finds $`{\mathbf{T}}_1`$ in the first iteration, applies it, then finds $`{\mathbf{T}}_2`$ for the points that already moved. A point of $`D`$ ends at $`{\mathbf{T}}_2 {\mathbf{T}}_1 {\mathbf{d}}`$: the newest step stands on the *left*. After $`n`$ iterations $`{\mathbf{T}} = {\mathbf{T}}_n \cdots {\mathbf{T}}_2 {\mathbf{T}}_1`$. The script writes the product as $`{\mathbf{T}}_1 {\mathbf{T}}_2 \cdots {\mathbf{T}}_n`$; with the points moved as in `icp()`, the order is the other way round.

`python3 check.py 1.3` tries the exercise of the script: $`M = \{(5,4), (6,2)\}`$ and $`D = \{(1.5,2.7), (2,0.5)\}`$ give $`\phi = 13.76`$ °

and $`{\mathbf{t}} = (4.18, 1.03)`$. Blocks 1.5 to 1.7 follow in [sections 3.4](#34-icp-in-the-loop) and [3.5](#35-pairs-that-do-not-belong).

- Step 1 for the exercise of the script: which point of $`M`$ is closest to $`(1.5, 2.7)`$, which to $`(2, 0.5)`$? Are these the right partners?
- Then how many iterations does ICP need for it? When does it need more?

> **✅ Checkpoint**
>
> `python3 check.py 1` shows 1.1 to 1.4 as *passes*.

## 3.2 Two scans of a room, without the simulator

⏱ 15 min

> **▶ Running**
>
> terminal 3:
>
> ```bash
> python3 student/synthetic.py
> ```

Now two scans, made up but as a laser scanner takes them: 360 beams 1 °

apart, up to 8 m, each range off by 1 cm. The room is a corridor with a box and a door into a side room. Scan 1 is the model $`M`$. Then the robot moves 0.6 m forward, 0.1 m to the left and turns by 20 °, and takes scan 2, the data $`D`$. Each scan is in the frame of the robot when it took it. `student/synthetic.py` (given) runs your `icp()` on them and draws one iteration after the other: $`M`$ grey, $`D`$ where ICP starts amber, $`D`$ after the iteration red, the pairs of step 1 light blue. A key or a click shows the next iteration. The terminal prints a line per iteration, at the end the true motion and how far ICP is off.

**Table 2:** The two scans of the room. Fill in the row 0 now, the other two in [section 3.5](#35-pairs-that-do-not-belong).

| `--d-max` in m | iterations | pairs that count | ICP: $`x`$, $`y`$ in m, $`\phi`$ in ° | off by, m and ° |
|---|---|---|---|---|
| 0 (all pairs) |   |   |   |   |
| 0.3 |   |   |   |   |
| 1.0 |   |   |   |   |

- How far does the first iteration move $`D`$? Why so little?
- Watch the pairs of the last iterations. Which points of $`D`$ have no partner in $`M`$? Why did scan 1 not see them? Where do their pairs pull $`D`$?
- Your own motions: `--x`, `--y` in metres, `--deg` in degrees, e.g. `python3 student/synthetic.py --deg 90`. How large may the motion be? Try `--deg 180`: what does ICP find, and why?

> **👁 What you should see**
>
> <img src="images/synthetic.png" alt="synthetic">
>
> `synthetic.py` with every pair counting: grey $`M`$, amber $`D`$ at the start, red $`D`$ at the end, light blue every third pair of the last iteration. Terminal 3:
>
> ```text
> iteration  1 | 360 of 360 pairs | error  539.0 mm | T: x  0.154 m, y  0.190 m, phi    4.41 deg
> iteration  2 | 360 of 360 pairs | error  462.9 mm | T: x  0.243 m, y  0.223 m, phi    6.53 deg
> iteration  3 | 360 of 360 pairs | error  426.3 mm | T: x  0.304 m, y  0.221 m, phi    8.56 deg
> ... (16 lines)
> iteration 20 | 360 of 360 pairs | error  205.0 mm | T: x  0.513 m, y  0.096 m, phi   20.43 deg
> iteration 21 | 360 of 360 pairs | error  205.0 mm | T: x  0.513 m, y  0.096 m, phi   20.44 deg
> ICP after 21 iterations: x  0.513 m, y  0.096 m, phi   20.44 deg
> the true motion:          x  0.600 m, y  0.100 m, phi   20.00 deg
> ICP is off by 0.087 m and 0.44 deg
> ```

> **✅ Checkpoint**
>
> Row 0 of [table 2](#32-two-scans-of-a-room-without-the-simulator) is filled in.

## 3.3 The scan as a message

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

From now on the scans come from the simulator, as messages of ROS. Start it (terminal 1) and look at one scan, in terminal 3:

```bash
ros2 topic hz /muster/scan
```

```bash
ros2 topic echo --once /muster/scan
```

```bash
ros2 interface show sensor_msgs/msg/LaserScan
```

`echo` prints a long list of `ranges`. Add `--field angle_increment` (or another field) to see one field only. Fill in [table 3](#33-the-scan-as-a-message).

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
> [table 3](#33-the-scan-as-a-message) is filled in.

## 3.4 ICP in the loop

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

> ✏️ **STUDENT 1.5** &nbsp; 📄 [`student/scan_odometry.py`, lines 33–37](https://github.com/christianpfitzner/ohm_icp/blob/master/student/scan_odometry.py#L33-L37) &nbsp; 💡 `python3 hint.py 1.5`
>
> **where** `scan_odometry.py`, `scan_to_points(msg)`
>
> **given** `msg`, one `LaserScan`; `ranges` $`= r_i`$ and `angles` $`= \alpha_i =`$ `angle_min` $`+\, i \cdot{}`$ `angle_increment` as numpy arrays
>
> **write** `points`, $`N \times 2`$: $`(r_i \cos\alpha_i,\ r_i \sin\alpha_i)`$ of every beam with an echo. Drop every beam without one ([table 3](#33-the-scan-as-a-message)) and every one below `range_min`
>
> **test** `python3 check.py 1.5`
>
> <details><summary>Placeholder 1.5 in <code>student/scan_odometry.py</code></summary>
>
> ```python
> # keep the beams with an echo: a range above range_min and below range_max (a beam without echo comes
> # back as range_max); then x = r cos(angle), y = r sin(angle) of the kept beams, one point per row
> # TODO STUDENT 1.5
> raise NotImplementedError("STUDENT 1.5")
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

Start the node. It starts where the odometry is. Watch RViz: grey the model, amber the new scan where ICP starts, red the new scan where ICP put it, light blue the pairs. In light grey the map of your ICP grows: every matched scan, drawn where your ICP says the robot was. Let the robot drive one full lap ($`\approx 40`$ s) and take the line `lap 1` of the monitor. Fill in [table 4](#34-icp-in-the-loop).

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
> `python3 check.py 1.5` and `1.6` pass, [table 4](#34-icp-in-the-loop) is filled in.

## 3.5 Pairs that do not belong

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

First the room of [section 3.2](#32-two-scans-of-a-room-without-the-simulator) again, in terminal 3: `python3 student/synthetic.py --d-max 0.3`, then with 1.0. Fill in [table 2](#32-two-scans-of-a-room-without-the-simulator). Watch the pairs of the far wall.

Then the loop. The default of the node is `d_max` = 0.3 m. Run one lap with it, then one with 1.0 m. Fill in [table 5](#35-pairs-that-do-not-belong) (the row 0 is from [table 4](#34-icp-in-the-loop)).

**Table 5:** One lap, ICP alone, three values of `d_max`. Fill in.

| `d_max` in m | driven in m | turned in ° | error in m | error in ° |
|---|---|---|---|---|
| 0 (all pairs) |   |   |   |   |
| 0.3 |   |   |   |   |
| 1.0 |   |   |   |   |

- Why does 1.0 m help less than 0.3 m, in the room and on the loop?
- The robot moved 0.6 m between the two scans of the room, 25 cm between two matches on a straight. What would happen with `d_max` = 0.1 m? Try it on the room.
- With `--d-max 0.3`, try the large motions of [section 3.2](#32-two-scans-of-a-room-without-the-simulator) again (`--deg 90`, `--x 1.5`). What does `d_max` need from the start of ICP?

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
> `python3 check.py 1` passes, [table 2](#32-two-scans-of-a-room-without-the-simulator) and [table 5](#35-pairs-that-do-not-belong) are filled in. With `d_max` = 0.3 m the heading error of ICP after one lap is less than half the one of the odometry.
