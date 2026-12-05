**Your own copy.** Fork `ohm_icp` on GitHub (button *Fork* at the top right), then clone your fork into the `src/` folder of your workspace. Update the simulator:

```bash
git clone git@github.com:<your-name>/ohm_icp.git
```

```bash
git -C ir-mecanum-lab pull
```

Commit after every task and push, so nothing is lost at the end of the session.

**Build.** Build once, then source the workspace in every new terminal:

```bash
colcon build --symlink-install --packages-select mecanum_lab_interfaces mecanum_lab ohm_icp
```

```bash
source install/setup.bash
```

You do not need to build again after a change to your code. Start the node again. Task 3 needs four packages of ROS. If `ros2 pkg list | grep slam_toolbox` prints nothing, install them:

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-teleop-twist-keyboard ros-jazzy-nav2-map-server ros-jazzy-tf2-tools
```

**Simulator.** One launch file starts the simulator in the hall `production`, the driver, the monitor and RViz. The robot starts to drive at once. The simulator has no window: RViz shows what the robot measures and what your node makes of it, never the hall. The first two parts of task 1 do without the simulator: you need it from [section 5](5-Task-1-the-scan-as-a-message) on.

```bash
ros2 launch ohm_icp icp.launch.py
```

The driver steers by the exact pose on `/muster/truth`. Your node never reads `/truth`: it has to find the motion from the scans (and the odometry) alone. The monitor compares with the truth.

**Your files.** `student/icp.py` (the algorithm) and `student/scan_odometry.py` (from the messages to the points, from the matches to the pose). You write the lines marked

```python
# the two centroids, and both sets shifted by their own centroid (eq. 4.5 to 4.8)
# TODO STUDENT 1.3
raise NotImplementedError("STUDENT 1.3")
```

Replace the `raise` line by your code. Each block has a red box in its task: *where* the block is, what is *given* there (variables already set, in the notation of the script), what to *write*, and the *test* that checks it.

> **numpy** for the point sets: a set of $`N`$ points is an $`N\times2`$ array, one point per row. `M[:, 0]` is the column of all $`x`$, `M[:, 1]` of all $`y`$; `M.mean(axis=0)` the mean of every column; `M - c` subtracts `c` from every row; `a * b` multiplies element by element, `np.sum(a)` adds up; `A @ B` is the matrix product; `np.linalg.inv(A)` the inverse.

**The node.** `student/icp_node.py` is given. It subscribes to the scan and the odometry, calls your functions and publishes the pose. It runs in a second terminal:

```bash
ros2 run ohm_icp icp_node.py --ros-args -p task:=1
```

If a function is not written yet, the node stops with `NotImplementedError: STUDENT 1.1`: that is the next one to write.

**Self check.** The tests try your functions on made-up point sets. In the folder `ohm_icp`:

```bash
python3 check.py 1.3
```

The same from any folder:

```bash
ros2 run ohm_icp check.py 1.3
```

`check.py 1.3` runs the tests of block 1.3 and shows what went wrong, `check.py 1` lists every block of task 1 as *empty*, *fails* or *passes*, `check.py` alone every block of the lab.

**Three terminals.** All of them in the workspace, sourced.

|  |  |  |
|---|---|---|
| terminal 1 | simulator, driver, monitor, RViz | the monitor prints here every 10 s |
| terminal 2 | your node | Ctrl-C and start again after every change |
| terminal 3 | tests, hints, plots, `ros2 topic` |   |

Task 3 needs a fourth one: there terminal 2 runs `slam_toolbox`, terminal 3 the keyboard you drive with. Every task starts with a box *Running*: what terminals 1 and 2 run. It ends with *What you should see*: the first lap and the monitor when the task is done. RViz uses the same colours: white the true path, blue the odometry, red your ICP. All three start where your node started.

**The monitor and the plots.** Each start of your node is a new run. Every 10 s the monitor prints, from the start of the run: how far the robot went (*driven*), how much it turned (*turned*, one lap is 360 °), and the error of the odometry and of ICP against the truth, in position and heading. After each lap it prints the errors again. The monitor writes every run to `runs/`; the last one as plots:

```bash
ros2 run ohm_icp plot_run.py
```

**Hints.** Stuck? Every block has three hints: the idea, how to write it in Python, and at last the code. Each call opens the next one, in the folder `ohm_icp`:

```bash
python3 hint.py 1.3
```

`python3 hint.py` alone shows the hints you have opened. The first hint of a block opens at once, the next one only after a try of your own (the `raise` line is gone) and five minutes after the previous one.

<img src="images/nodegraph.png" alt="nodegraph">

*Figure 1: The nodes and topics of the lab. Red: your node. Grey: given.*
