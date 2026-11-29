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

**Table 2:** The two scans of the room. Fill in the row 0 now, the other two in [section 7](7-Task-1-pairs-that-do-not-belong).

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
> ICP converges, but not to the truth: every point of $`D`$ gets a partner, also the points of a wall that is only in scan 2. [Section 7](7-Task-1-pairs-that-do-not-belong) gives these pairs the weight 0.
