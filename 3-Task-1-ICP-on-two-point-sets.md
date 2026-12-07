⏱ 40 min

> **▶ Running**
>
> terminal 3:
>
> ```bash
> python3 check.py 1.2
> ```

First the algorithm itself, without ROS: `icp.py`, the four steps of the script.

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
> and as one transform $`{\mathbf{T}} = \big(\begin{smallmatrix} \cos\phi & -\sin\phi & t_x\\ \sin\phi & \cos\phi & t_y\\ 0&0&1 \end{smallmatrix}\big)`$ (4.18).

> ✏️ **STUDENT 1.2** &nbsp; 📄 [`student/icp.py`, lines 48–52](https://github.com/christianpfitzner/ohm_icp/blob/master/student/icp.py#L48-L52) &nbsp; 💡 `python3 hint.py 1.2`
>
> **where** `icp.py`, `closest_points(D, M)`, step 1, brute force
>
> **given** `D` ($`N_d \times 2`$), `M` ($`N_m \times 2`$); `diff`, all differences $`{\mathbf{d}}_j - {\mathbf{m}}_i`$, an $`N_d \times N_m \times 2`$ array
>
> **write** `index`: for every row $`j`$ of `D` the row of the closest $`{\mathbf{m}}_i`$; `distance`: that distance, not squared. Both have $`N_d`$ entries
>
> **test** `python3 check.py 1.2`
>
> <details><summary>Placeholder 1.2 in <code>student/icp.py</code></summary>
>
> ```python
> # the squared distance of every d_j to every m_i (sum over the last axis of diff); then per row the
> # column of the smallest one (np.argmin), and that smallest distance itself, not squared
> # TODO STUDENT 1.2
> raise NotImplementedError("STUDENT 1.2")
> return index, distance
> ```
>
> </details>

> ✏️ **STUDENT 1.3** &nbsp; 📄 [`student/icp.py`, lines 65–67](https://github.com/christianpfitzner/ohm_icp/blob/master/student/icp.py#L65-L67) &nbsp; 💡 `python3 hint.py 1.3`
>
> **where** `icp.py`, `best_transform(M, D)`, first block
>
> **given** `M`, `D`, both $`N \times 2`$: row $`i`$ of `M` and row $`i`$ of `D` are pair $`i`$
>
> **write** `c_m` $`= {\mathbf{c}}_m`$, `c_d` $`= {\mathbf{c}}_d`$, `Mc` $`= M'`$, `Dc` $`= D'`$ of (4.5–4.8)
>
> **test** with 1.4: `python3 check.py 1.3`
>
> <details><summary>Placeholder 1.3 in <code>student/icp.py</code></summary>
>
> ```python
> # the two centroids, and both sets shifted by their own centroid (eq. 4.5 to 4.8)
> # TODO STUDENT 1.3
> raise NotImplementedError("STUDENT 1.3")
> ```
>
> </details>

> ✏️ **STUDENT 1.4** &nbsp; 📄 [`student/icp.py`, lines 68–71](https://github.com/christianpfitzner/ohm_icp/blob/master/student/icp.py#L68-L71) &nbsp; 💡 `python3 hint.py 1.4`
>
> **where** `icp.py`, `best_transform(M, D)`, second block
>
> **given** `c_m`, `c_d`, `Mc`, `Dc` from 1.3; `rotation(phi)` $`= {\mathbf{R}}(\phi)`$, $`2 \times 2`$
>
> **write** `phi` $`= \phi`$ of (4.14) with `math.atan2`, `t` $`= {\mathbf{t}}`$ of (4.17). The `return se2(...)` of (4.18) is below your lines
>
> **test** `python3 check.py 1.4`: the exercise of the script and known motions
>
> <details><summary>Placeholder 1.4 in <code>student/icp.py</code></summary>
>
> ```python
> # the angle from the two sums of eq. 4.14 with math.atan2; then the translation of eq. 4.17
> # TODO STUDENT 1.4
> raise NotImplementedError("STUDENT 1.4")
> return se2(t[0], t[1], phi)
> ```
>
> </details>

> ✏️ **STUDENT 1.5** &nbsp; 📄 [`student/icp.py`, lines 88–92](https://github.com/christianpfitzner/ohm_icp/blob/master/student/icp.py#L88-L92) &nbsp; 💡 `python3 hint.py 1.5`
>
> **where** `icp.py`, `apply_step(T_step, T, D_now)`, step 3. `icp()` below it is the loop of steps 1 to 4 and is given: it calls your functions of 1.2 to 1.5 in each iteration
>
> **given** `T_step`, the transform step 2 found in this iteration; `T`, the transform of all iterations before; `D_now`, the points of $`D`$ moved by `T`; `transform(T, P)` moves every row of `P`
>
> **write** two lines: `D_now` moved by `T_step`; `T` with `T_step` added (the note below)
>
> **test** `python3 check.py 1.5`
>
> <details><summary>Placeholder 1.5 in <code>student/icp.py</code></summary>
>
> ```python
> # D_now moved by T_step (transform(T_step, D_now)); then T with T_step added: the matrix product, T_step on
> # the left
> # TODO STUDENT 1.5
> raise NotImplementedError("STUDENT 1.5")
> return T, D_now
> ```
>
> </details>

> The order of the product. ICP finds $`{\mathbf{T}}_1`$ in the first iteration, applies it, then finds $`{\mathbf{T}}_2`$ for the points that already moved. A point of $`D`$ ends at $`{\mathbf{T}}_2 {\mathbf{T}}_1 {\mathbf{d}}`$: the newest step stands on the *left*. After $`n`$ iterations $`{\mathbf{T}} = {\mathbf{T}}_n \cdots {\mathbf{T}}_2 {\mathbf{T}}_1`$.

`python3 check.py 1.4` also tries the exercise of the script ($`M = \{(5,4), (6,2)\}`$, $`D = \{(1.5,2.7), (2,0.5)\}`$ gives $`\phi = 13.76`$ °

and $`{\mathbf{t}} = (4.18, 1.03)`$) and a room with a box in it, moved and turned. Blocks 1.1, 1.6 and 1.7 stay open until the next tasks.

> **✅ Checkpoint**
>
> `python3 check.py 1` shows 1.2 to 1.5 as *passes*. Why is one iteration enough for the exercise of the script, and not for the room?
