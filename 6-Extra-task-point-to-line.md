*if time is left*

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
> ros2 run ohm_icp icp_node.py --ros-args -p task:=1 -p metric:=line
> ```

ICP alone came out some 6 % short in [table 5](3-Task-1-ICP-alone#35-pairs-that-do-not-belong): each match finds a little less motion than the robot made. Two scans hit a wall at different places. The true partner of a point $`{\mathbf{d}}_i`$ is a place on the wall between two points of $`M`$, not a point of $`M`$. Point-to-point pulls $`{\mathbf{d}}_i`$ onto its closest point $`{\mathbf{m}}_i`$ and stops where every point sits on an old neighbour. Point-to-line only counts the distance of the moved point to the line through $`{\mathbf{m}}_i`$ along the wall, the line with the normal $`{\mathbf{n}}_i`$ (fig. 5). Sliding along the wall costs nothing:

```math
E_\text{line}({\mathbf{R}}, {\mathbf{t}}) = \sum_i \big({\mathbf{n}}_i{^{\mathsf{T}}} ({\mathbf{R}} {\mathbf{d}}_i + {\mathbf{t}} - {\mathbf{m}}_i)\big)^2 .
```

There is no closed form as (4.14). For a small angle $`{\mathbf{R}}(\phi)\, {\mathbf{d}} \approx {\mathbf{d}} + \phi\,(-d_y,\ d_x){^{\mathsf{T}}}`$, and each distance becomes linear in $`{\mathbf{u}} = (t_x,\ t_y,\ \phi){^{\mathsf{T}}}`$:

```math
e_i \approx r_i + {\mathbf{J}}_i {\mathbf{u}} , \qquad r_i = {\mathbf{n}}_i{^{\mathsf{T}}} ({\mathbf{d}}_i - {\mathbf{m}}_i) , \qquad {\mathbf{J}}_i = \big(n_x,\ \ n_y,\ \ n_y d_x - n_x d_y\big) .
```

With all pairs stacked, the $`{\mathbf{u}}`$ with the smallest $`\sum_i e_i^2`$ solves the $`3\times3`$ system $`{\mathbf{J}}{^{\mathsf{T}}} {\mathbf{J}}\, {\mathbf{u}} = -{\mathbf{J}}{^{\mathsf{T}}} {\mathbf{r}}`$. That is step 2; steps 1, 3 and 4 stay as they are.

<img src="images/pointline.png" alt="pointline">

*Figure 5: One wall, scanned twice. Grey the points of $`M`$, amber those of $`D`$, blue the error of each pair, dashed red the line through $`{\mathbf{m}}_i`$. Left, point-to-point: the smallest error moves $`D`$ onto the old points, also along the wall. Right, point-to-line: only the part along $`{\mathbf{n}}_i`$ counts, so $`D`$ moves straight onto the wall.*

The normal at $`{\mathbf{m}}_i`$ comes from $`{\mathbf{m}}_i`$ and its four closest neighbours in $`M`$. Shifted by their mean they scatter along the wall and hardly across it. Of their $`2\times2`$ scatter matrix $`{\mathbf{C}} = \sum {\mathbf{p}}\,' {\mathbf{p}}\,'^{\mathsf T}`$ the eigenvector to the larger eigenvalue points along the wall, the one to the smaller eigenvalue across it: the normal.

> ✏️ **STUDENT Z.1** &nbsp; 📄 [`student/icp.py`, lines 182–185](https://github.com/christianpfitzner/ohm_icp/blob/master/student/icp.py#L182-L185) &nbsp; 💡 `python3 hint.py Z.1`
>
> **where** `icp.py`, `normals(M, k)`, inside the loop over the points
>
> **given** `P`, $`k\times2`$: the point and its $`k-1`$ closest neighbours; `np.linalg.eigh(C)` gives the eigenvalues ascending and the eigenvectors as columns, of length 1
>
> **write** `N[i]`, the eigenvector of $`{\mathbf{C}}`$ to the smaller eigenvalue
>
> **test** `python3 check.py Z.1`
>
> <details><summary>Placeholder Z.1 in <code>student/icp.py</code></summary>
>
> ```python
> # the neighbours shifted by their mean, their 2 x 2 scatter matrix C = P'^T P'; the normal is the
> # eigenvector of C to the smaller eigenvalue (np.linalg.eigh sorts them ascending, vectors as columns)
> # TODO STUDENT Z.1
> raise NotImplementedError("STUDENT Z.1")
> ```
>
> </details>

> ✏️ **STUDENT Z.2** &nbsp; 📄 [`student/icp.py`, lines 204–207](https://github.com/christianpfitzner/ohm_icp/blob/master/student/icp.py#L204-L207) &nbsp; 💡 `python3 hint.py Z.2`
>
> **where** `icp.py`, `best_transform_line(M, D, N)`
>
> **given** `M`, `D`, `N`, all $`N\times2`$: row $`i`$ of each belongs to pair $`i`$
>
> **write** `r` ($`N`$ numbers), `J` ($`N\times3`$) and `u` with `np.linalg.solve`. The `return se2(...)` is below your lines
>
> **test** `python3 check.py Z.2`
>
> <details><summary>Placeholder Z.2 in <code>student/icp.py</code></summary>
>
> ```python
> # r (N numbers), J (N x 3), then u from J^T J u = -J^T r with np.linalg.solve
> # TODO STUDENT Z.2
> raise NotImplementedError("STUDENT Z.2")
> return se2(u[0], u[1], u[2])
> ```
>
> </details>

First the room: `python3 student/synthetic.py --metric line --d-max 0.3`. Then the loop: one lap with the node as in *Running* (`d_max` 0.3 is the default). Fill in table 8; the row point-to-point is from [table 2](3-Task-1-ICP-alone#32-two-scans-of-a-room-without-the-simulator) and [table 5](3-Task-1-ICP-alone#35-pairs-that-do-not-belong).

**Table 8:** Point-to-point and point-to-line, both with `d_max` 0.3. Fill in.

| step 2 | iterations | off by, m | driven in m | error, m and ° | iterations |
|---|---|---|---|---|---|
| point-to-point |   |   |   |   |   |
| point-to-line |   |   |   |   |   |

- Why is the path of point-to-line no longer too short?
- Why does point-to-line need fewer iterations?
- A long corridor, nothing but two parallel walls: every normal points across. Which part of $`{\mathbf{u}}`$ can point-to-line not find there? What does that do to $`{\mathbf{J}}{^{\mathsf{T}}} {\mathbf{J}}`$?

> **👁 What you should see**
>
> <img src="images/run_line.png" alt="run_line">
>
> `metric:=line`; the first lap after the start of the node: white the truth, blue the odometry, red ICP. Terminal 1, the monitor (the numbers change from run to run, the ms with the computer):
>
> ```text
> t   10.1 s | driven: truth   4.5 m, odom   4.7 m, ICP   4.4 m | turned: truth   88, odom   92, ICP   89 deg | error: odom 0.11 m  3.1 deg, ICP 0.11 m  0.1 deg
> t   20.1 s | driven: truth   9.4 m, odom   9.7 m, ICP   9.3 m | turned: truth  180, odom  187, ICP  180 deg | error: odom 0.18 m  5.4 deg, ICP 0.12 m  0.5 deg
> t   30.1 s | driven: truth  14.2 m, odom  14.7 m, ICP  14.2 m | turned: truth  270, odom  281, ICP  271 deg | error: odom 0.50 m  8.3 deg, ICP 0.12 m  0.4 deg
> t   40.1 s | driven: truth  19.1 m, odom  19.7 m, ICP  18.9 m | turned: truth  360, odom  375, ICP  361 deg | error: odom 0.45 m 11.1 deg, ICP 0.22 m  0.8 deg
> lap 1 (19 m): odom 0.45 m 10.9 deg | ICP 0.25 m  0.8 deg | 81 matches, 9 iterations and 41 ms per match
> ```
