<div align="center">

<img src="images/cover.jpg" width="100%" alt="Cover page. Universiti Kebangsaan Malaysia (UKM), Bachelor of Mechanical Engineering (Hons.), KKMM4833 Manufacturing Automation. Automated Safety Helmet Sorting with a KUKA KR16 Robot Arm: Implementation of Robot Arm Simulation in Assembly Lines. Group members: Muhammad Syafirul Bin Mohd Riza (A203189), Aiman Zulhakim Bin Mohamad (A202610), Ng Zhi Wei (A200684).">

<br><br>

<a href="https://syafirulriza.github.io/PROJECT-AUTOMATION-G4/"><img src="images/website_banner.jpg" width="100%" alt="Open the 3D website: watch the robot sort helmets, take the arm apart and move each joint yourself"></a>

### 👉 [**CLICK HERE TO OPEN THE 3D WEBSITE**](https://syafirulriza.github.io/PROJECT-AUTOMATION-G4/)

**3D animation, exploded view of the arm and manual joint control. It opens in your browser, with nothing to install.**

</div>

---

## Overview

A six-axis KUKA KR16 picks safety helmets from a conveyor and sorts them by colour into three pails. The cell was built and simulated in CoppeliaSim.

![Safety helmet sorting cell in CoppeliaSim](images/cell_overview.jpg)

| Result from the simulation | Value |
|---|---:|
| Helmets placed in the correct pail | 134 of 134 (two 300 s runs) |
| Average cycle time | 4.2 s per helmet |
| Time for two helmets | 8.4 s on average, 9.5 s at most |
| Estimated output | about 850 helmets per hour |
| Largest forward kinematics error against the simulation | 0.002 mm |

## Contents

1. [Introduction](#1-introduction)
2. [Literature review](#2-literature-review)
3. [Robot arm](#3-robot-arm)
4. [Case study: helmet sorting cell](#4-case-study-helmet-sorting-cell)
5. [Manufacturing process](#5-manufacturing-process)
6. [Denavit-Hartenberg parameters](#6-denavit-hartenberg-parameters)
7. [Forward kinematics](#7-forward-kinematics)
8. [Inverse kinematics](#8-inverse-kinematics)
9. [Simulation](#9-simulation)
10. [Results](#10-results)
11. [Advantages, disadvantages and other issues](#11-advantages-disadvantages-and-other-issues)
12. [Conclusion](#12-conclusion)

## Repository guide

| Folder or file | Contents |
|---|---|
| [`simulation/`](simulation/) | CoppeliaSim scene (zip) and its four Lua scripts |
| [`kinematics/`](kinematics/) | Python script for the DH, forward and inverse kinematics calculations |
| [`data/`](data/) | 134-helmet test results, FK/IK pose errors, joint log, cycle times and scene DH table from the simulation |
| [`robot/`](robot/) | KR16 URDF and STL parts |
| [`images/`](images/), [`videos/`](videos/) | Figures and demonstration video |
| [`index.html`](index.html), [`viewer/`](viewer/) | Project website: 3D replay of the recorded motion, exploded view and joint control |

---

## 1. Introduction

### Background

Safety helmets are a type of personal protective equipment (PPE). They are made in several colours so that people on a site can be recognised by their role. Meanings differ between companies, and the site's own policy always comes first. Common meanings are [6]:

| Helmet | Common role |
|---|---|
| ⚪ White | Managers, engineers and supervisors |
| 🔵 Blue | Technical trades, such as electricians and carpenters |
| 🟡 Yellow | General workers and plant operators |

Sorting helmets by hand at the end of a moulding line is repetitive. Tired workers can put helmets in the wrong place, and the line can only move as fast as they sort. This project uses a six-axis KUKA KR16 to do the sorting instead.

### Objectives

| Objective | Where it is covered |
|---|---|
| 1. Model and analyse the kinematics of the KUKA KR16 using Denavit-Hartenberg (DH) parameters | Sections 6, 7 and 8 |
| 2. Simulate a high-speed helmet colour sorting line in CoppeliaSim | Section 9 |
| 3. Evaluate the effect of automation on sorting efficiency, positioning precision, cycle time and operational trade-offs | Sections 10 and 11 |

## 2. Literature review

### Types of industrial robot arms

Industrial robots are often placed in six practical groups. The choice depends on the motion, speed, payload and working space needed. The groups can overlap: cobots and palletizing robots are usually articulated arms built for a special job.

| Robot type | Strength | Fit for this cell |
|---|---|---|
| ✅ **Articulated (used here)** | Large workspace, any tool orientation | Reaches over the pail rims and around the conveyor |
| SCARA | Very fast in the horizontal plane | Short vertical stroke compared with the pail height |
| Delta | Fastest for light parts | Must hang above the cell, with a limited working height |
| Gantry (Cartesian) | Covers large rectangular areas in straight lines | Needs a large frame around the cell |
| Collaborative (cobot) | Can work near people at limited speed and force | The speed limit would lengthen the cycle |
| Palletizing | Stacks heavy loads level | Helmets are light and are dropped into pails, not stacked |

The KR16 was chosen because it combines enough reach, spare payload and a wrist that can point the tool at a curved helmet shell.

### Industrial applications and related work

Six-axis arms are widely used in plastics and automotive factories to unload moulding machines, move parts and inspect them. Three studies are close to this project:

| Study | What was done | Link to this project |
|---|---|---|
| Claassen (2015) [7] | Used a KUKA KR16-2 in a physical test cell to move the blank holder between a heater and a press for thermoplastic composite parts | Shows the same robot family handling material in a plastics process |
| Khan et al. (2019) [8] | Developed a colour sorting robotic arm | Same task: sorting objects by colour |
| Bhapkar et al. (2024) [9] | Developed a colour sorting arm that picks up and drops objects | Same pick, move and release sequence |

This project applies the same idea to safety helmets coming from a moulding machine.

## 3. Robot arm

The robot is a **KUKA KR16**, an articulated arm with six revolute joints. The first three axes position the wrist. The last three axes meet at one point (a spherical wrist) and set the tool orientation.

| Axis | Movement | Range |
|---|---|---:|
| A1 | Rotates the whole arm about the base | ±185° |
| A2 | Swings the lower arm | −155° to +35° |
| A3 | Swings the upper arm | −130° to +154° |
| A4 | Rolls the forearm | ±350° |
| A5 | Bends the wrist | ±130° |
| A6 | Rotates the flange | ±350° |

The ranges come from [`robot/kr16_2.urdf`](robot/kr16_2.urdf). The rated payload is 16 kg and the reach is about 1.61 m.

### Mechanism

![KR16 with its main parts C1 to C5, the vacuum cup and the turning direction of its six axes A1 to A6](images/kr16_mechanism.jpg)

The arm stands on a fixed base frame and has two groups of axes. The **main axes** (A1 to A3) move the tool to the right place. The **wrist axes** (A4 to A6) turn it to the right angle. The arrows in the picture show how each axis turns.

| Part | Moved by | Role in this cell |
|---|---|---|
| C5 Base frame | Fixed | Carries the whole arm |
| C4 Rotating column | A1 | Sweeps the arm between the conveyor and the pails |
| C3 Link arm | A2 | Sets how far the arm reaches |
| C2 Arm | A3 | Sets the working height and clears the pail rims |
| C1 Wrist | A4, A5, A6 | Rolls, bends and rotates the tool, so the vacuum cup points straight down |

## 4. Case study: helmet sorting cell

An injection moulding machine produces helmets in white, blue and yellow. They leave the machine in random order, so they must be separated before packing. Doing this by hand is repetitive work beside moving machinery.

| Cell component | Role |
|---|---|
| Conveyor | Carries helmets from the moulding machine at 0.10 m/s |
| Proximity sensor | Detects a helmet at the pick point and stops the belt |
| KUKA KR16 with vacuum cup | Picks, carries and releases the helmet |
| White, blue and yellow pails | One destination for each colour |
| Fence, signal tower and signs | Represent the safety measures of a real cell |

| Picking a helmet | Releasing it above the pail |
|---|---|
| ![Robot picking a yellow helmet](images/pick.jpg) | ![Robot above the yellow pail](images/place.jpg) |

### Pick-and-place and colour sorting workflow

```mermaid
flowchart LR
    A[Helmet arrives] --> B[Sensor stops belt]
    B --> C[Read colour]
    C --> D[Pick with vacuum cup]
    D --> E[Move above matching pail]
    E --> F[Release helmet into pail]
    F --> G[Return above pick point]
    G --> A
```

Some steps are simplified in the simulation:

| Step | In a real cell | In this simulation |
|---|---|---|
| 1. Infeed | Mixed helmets arrive from moulding or inspection | Helmets are created in random colours on the belt |
| 2. Colour detection | A camera or RGB sensor identifies the colour | The program reads the colour directly from the helmet |
| 3. Pick | The gripper grasps the shell and lifts it clear | The belt stops, and the vacuum cup comes straight down on the crown |
| 4. Transfer and sort | The arm follows a collision-free path to the matching bin, then returns | The arm moves in a straight line above the matching pail, releases the helmet and returns |

The belt restarts as soon as the picked helmet leaves the sensor, so the next helmet moves up while the robot is still working. The arm leaves the pail while the released helmet is still falling.

## 5. Manufacturing process

Helmets are separate, countable products, so this is **discrete manufacturing**. A helmet is made in three main steps:

```mermaid
flowchart LR
    A["Injection moulding<br>HDPE or ABS shell"] --> B["Sorting by colour<br>this project"]
    B --> C["Assembly<br>harness and chin strap"]
    style B fill:#ef5a14,color:#ffffff,stroke:#ef5a14
```

**Injection moulding** suits **mass production** of identical plastic parts. The robot does the **material handling and sorting** step that follows. This step can be done at three levels of automation:

| Level | How the sorting is done |
|---|---|
| Manual | Workers pick and sort every helmet |
| Hybrid (semi-automated) | Workers and machines share the work, for example a conveyor brings the helmets to a worker |
| ✅ **Automated (used here)** | A robot picks and sorts every helmet |

Automation suits this task because every helmet has the same rigid shape. The robot can use the same grip for all three colours.

The cell is an example of **programmable automation**. Changing the pail positions or adding a colour means editing the program and target points, not rebuilding the machine.

## 6. Denavit-Hartenberg parameters

Each row of a DH table moves from one joint frame to the next using four values: joint angle θ, link offset d, link length a and link twist α.

$$
{}^{i-1}T_i=\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i\\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i\\
0 & \sin\alpha_i & \cos\alpha_i & d_i\\
0 & 0 & 0 & 1
\end{bmatrix}
$$

### 6.1 Full-size KUKA KR16

![DH frames of the KR16](images/dh_frames.png)

| i | θᵢ | dᵢ (mm) | aᵢ (mm) | αᵢ |
|---|---|---:|---:|---:|
| 1 | −A1 | 675 | 260 | −90° |
| 2 | A2 | 0 | 680 | 0° |
| 3 | A3 − 90° | 0 | −35 | −90° |
| 4 | −A4 | 670 | 0 | 90° |
| 5 | A5 | 0 | 0 | −90° |
| 6 | 180° − A6 | 158 | 0 | 0° |

A1, A4 and A6 are negative because KUKA defines those axes as positive in the opposite direction. This table was compared with the URDF at 2,000 random poses and gave the same result each time.

### 6.2 Robot in the simulation scene

The arm in the scene is a scaled model, about 63% of full size, so the cell stays compact. Its DH values were taken from the actual joint axes in CoppeliaSim. Here qᵢ is the joint angle in the scene and the table includes the vacuum cup.

| i | θᵢ | dᵢ (mm) | aᵢ (mm) | αᵢ |
|---|---|---:|---:|---:|
| 1 | q₁ | 300.6 | 163.3 | −90° |
| 2 | q₂ − 112.16° | 0 | 425.0 | 0° |
| 3 | q₃ + 32.16° | 3.0 | 0.8 | 90° |
| 4 | q₄ | −415.0 | 18.8 | −90° |
| 5 | q₅ + 15.00° | 5.0 | −15.7 | 90° |
| 6 | q₆ − 142.03° | −157.1 | 9.0 | 0° |

The small values, such as 3.0 mm and 5.0 mm, exist because the joints were positioned on the imported model by hand. The full-precision values are in [`data/scene_dh.csv`](data/scene_dh.csv).

## 7. Forward kinematics

Forward kinematics finds the tool pose from the joint angles by multiplying the six matrices:

$$
{}^{0}T_6={}^{0}T_1\,{}^{1}T_2\,{}^{2}T_3\,{}^{3}T_4\,{}^{4}T_5\,{}^{5}T_6
$$

### Worked example: full-size KR16

For A1 to A6 = (30°, −60°, 90°, 0°, 60°, 0°):

$$
{}^{0}T_6=\begin{bmatrix}
-0.866 & 0.500 & 0 & 1.0070\\
0.500 & 0.866 & 0 & -0.5814\\
0 & 0 & -1 & 0.7406\\
0 & 0 & 0 & 1
\end{bmatrix}
$$

The flange is at **(1007.0, −581.4, 740.6) mm**. The third column is (0, 0, −1), so the tool points straight down, as needed for picking from above.

### Check against the simulation

At the pick point, the scene joints read (−54.45°, 51.26°, −25.30°, −6.02°, 36.62°, −46.86°). The DH table in section 6.2 gives a tool position of (−0.862, 0.050, 0.371) m in scene coordinates, which matches the programmed pick point. Over 3,001 logged positions, the largest difference was 0.002 mm.

## 8. Inverse kinematics

Inverse kinematics finds the joint angles that reach a wanted pose. Because the KR16 has a spherical wrist, position and orientation can be solved separately.

**Step 1. Wrist centre.** Move back from the flange along the tool axis:

$$
p_w=p-d_6\,z_6
$$

**Step 2. Axis A1 and the arm plane.**

$$
A_1=-\mathrm{atan2}(p_{wy},p_{wx}),\qquad r=\sqrt{p_{wx}^2+p_{wy}^2}-a_1,\qquad s=p_{wz}-d_1
$$

**Step 3. Axes A2 and A3.** With the forearm length and its offset angle

$$
L_3=\sqrt{d_4^2+a_3^2},\qquad \gamma=\mathrm{atan2}(-a_3,d_4)
$$

the cosine rule gives

$$
\cos\beta=\frac{r^2+s^2-a_2^2-L_3^2}{2a_2L_3},\qquad A_3=\beta-\gamma
$$

$$
A_2=\mathrm{atan2}(-s,r)-\mathrm{atan2}(L_3\sin\beta,\;a_2+L_3\cos\beta)
$$

**Step 4. Axes A4 to A6.** These come from the remaining rotation, R₃₆ = R₀₃ᵀ R₀₆:

$$
A_5=\arccos(R_{33}),\qquad A_4=-\mathrm{atan2}(-R_{23},-R_{13}),\qquad A_6=180^\circ-\mathrm{atan2}(-R_{32},R_{31})
$$

### Worked example

Using the flange pose from section 7:

| Quantity | Result |
|---|---:|
| Wrist centre | (1007.0, −581.4, 898.6) mm |
| r, s | 902.7 mm, 223.6 mm |
| L₃, γ | 670.9 mm, 2.99° |
| cos β, β | −0.0522, 92.99° |
| A1, A2, A3 | 30°, −60°, 90° |
| A4, A5, A6 | 0°, 60°, 0° |

The original joint angles are recovered. The elbow (±β) and wrist (±A5) signs give other valid solutions, so a real controller chooses the one within the joint limits and closest to the current position.

**In CoppeliaSim**, the scene uses the built-in numerical solver instead. It tries a fast pseudo-inverse solution first, then falls back to a damped least-squares method near singular or unreachable poses.

To repeat these calculations, install NumPy and run:

```
python kinematics/kr16_kinematics.py
```

### Errors at the pick and place poses

Two further simulation runs were logged at full precision. The tool pose was checked at 100 poses, 50 picks and 50 places, against the poses programmed in the scene. The table shows the largest error at each pose.

| Pose | Checks | FK position error | FK orientation error |
|---|---:|---:|---:|
| Pick point | 50 | 0.0012 mm | 0.00002° |
| White pail | 20 | 0.00002 mm | 0.00004° |
| Blue pail | 14 | 0.00007 mm | 0.00005° |
| Yellow pail | 16 | 0.0002 mm | 0.00007° |

The inverse kinematics was also solved separately from CoppeliaSim, using a numerical method on the DH table in section 6.2. The joint angles agreed with CoppeliaSim within 0.0003°. Results for every pose are in [`data/pose_errors.csv`](data/pose_errors.csv).

- The DH and tool frames were aligned once at the start position, then left unchanged for all 100 poses.
- While moving, the tool trails its moving target by up to 55 mm, which is one 0.05 s simulation step. It has caught up at every pick and place.
- The results show that the calculations agree with the simulation. They do not include the calibration error, gear play or arm bending of a real robot.

## 9. Simulation

![Recorded demonstration of the sorting cell](images/demo.gif)

[Watch the full video](videos/helmet_sorting_demo.mp4)

| Top view | Front view |
|---|---|
| ![Top view](images/top_view.jpg) | ![Front view](images/front_view.jpg) |

| Script | Purpose |
|---|---|
| [`helmet_spawner.lua`](simulation/scripts/helmet_spawner.lua) | Creates a helmet in a random colour after every 2.25 s of belt movement |
| [`conveyor_sensor.lua`](simulation/scripts/conveyor_sensor.lua) | Stops the belt when a helmet arrives and tells the robot which helmet has arrived |
| [`robot_controller.lua`](simulation/scripts/robot_controller.lua) | Runs the pick, colour check and place sequence |
| [`ik_solver.lua`](simulation/scripts/ik_solver.lua) | Solves the inverse kinematics at every time step |

### Run the scene

1. Download and extract [`simulation/Helmet_Sorting_KR16.zip`](simulation/Helmet_Sorting_KR16.zip).
2. Open `Helmet_Sorting_KR16.ttt` in CoppeliaSim. The project used version 4.10.
3. Press **Start simulation**.

The scripts are already inside the scene. The copies in `simulation/scripts/` are for reading.

## 10. Results

The cell is programmed to sort two helmets within 10 s. The scene was run twice for 300 s. A cycle is measured from one pick to the next. Helmet colours are random, so another run will have a different mix.

![Results summary: 134 of 134 helmets in the correct pail, 4.2 s per helmet, 8.4 s for two helmets, about 850 helmets per hour](images/results_summary.jpg)

In all the graphics below, white, blue and yellow stand for the helmet colour and its pail. Orange stands for the robot.

### Sorting success and cycle time

| Destination | Helmets | Correct | Success | Average cycle |
|---|---:|---:|---:|---:|
| ⚪ White pail | 45 | 45 | 100% | 3.9 s |
| 🔵 Blue pail | 45 | 45 | 100% | 4.1 s |
| 🟡 Yellow pail | 44 | 44 | 100% | 4.7 s |
| **All** | **134** | **134** | **100%** | **4.2 s** |

Cycles ranged from 3.9 s to 4.8 s. Two helmets in a row took 8.4 s on average and 9.5 s at most. Results for every helmet are in [`data/sorting_test_134.csv`](data/sorting_test_134.csv).

![Average cycle time for each pail](images/cycle_time.png)

### Cycle settings

| Setting | Value |
|---|---|
| Speed limit per axis | 0.9 m/s |
| Acceleration | 3 m/s² |
| Belt speed | 0.10 m/s |
| Pause to grip | 0.15 s |
| Pause to release | 0.10 s, then the helmet falls while the arm returns |
| Waiting position | Directly above the pick point |

The belt sensor reacts only to helmets, so it ignores the robot waiting above the belt.

### Joint speeds

The highest joint speeds after start-up were compared with the KR16 limits in the URDF.

![Highest speed of each joint as a share of its limit: joint 1 95 of 156, joint 2 77 of 156, joint 3 119 of 156, joint 4 10 of 330, joint 5 45 of 330, joint 6 100 of 615 degrees per second](images/joint_speed.png)

The full grey bar is the speed limit and the orange part is the speed the joint reached. Joint 3 works the hardest, at 76% of its limit. Joint 4 hardly moves.

All joints stay within their speed limits. Motor torque and suction strength at this acceleration were not checked.

### Failure and exception log

| Result | Event | Count | Notes |
|:---:|---|---:|---|
| ✅ | Missed picks | 0 | Helmets were at most 3.8 mm off-centre |
| ✅ | Dropped or lost helmets | 0 | None fell off the belt |
| ✅ | Colour misclassifications | 0 | Colour is read directly from the object |
| ✅ | Moving arm touching the pails, conveyor or fence | 0 | Checked every 0.1 s; contact between the arm's own links was not checked |
| ⚠️ | Helmet passing through its pail | 134 of 134 | The programmed resting point is too low; at least 48 also passed through the floor |

> [!WARNING]
> The 100% success rate applies to the simulation only. Suction loss, slipping and camera errors are not modelled, so they could not occur in this test.

### Motion in detail

These figures come from a separate 300 s run, logged at 20 samples per second.

#### Joint angles

![Joint angles over four cycles](images/joint_angles.png)

Each small graph shows one joint. The horizontal axis is time and the vertical axis is the joint angle. A dashed line marks the moment a helmet is picked, so the space between two dashed lines is one full cycle. The background colour shows which helmet is being sorted: white, white, blue, then yellow. White cycles have a light grey background.

- **Flat line:** the joint is not moving, for example while the cup grips or releases a helmet.
- **Steep line:** the joint is turning quickly.
- **Peak or dip:** the arm has reached the pail. It then returns to the pick point, so the curve comes back to where it started.

| Joint | What the graph shows |
|---|---|
| 1 | Turns the whole arm from the conveyor (−54°) to the white (−9°), blue (12°) or yellow pail (30°). The peak is higher for a farther pail. |
| 2 and 3 | Work together to stretch and fold the arm, which sets its reach and height. They move most for the yellow pail. |
| 4 | Changes by only about 8°, because the forearm hardly needs to roll. |
| 5 | Bends the wrist so the cup keeps pointing straight down while joints 2 and 3 move. |
| 6 | Turns the opposite way to joint 1, so the helmet keeps facing the same direction while the arm swings. |

The same shapes repeat in every cycle, and the curves have no sudden jumps. This shows that the motion is smooth and repeatable. The angles are measured from the scene model's own zero position, so they cannot be compared directly with the KR16 axis ranges in section 3.

#### Tool path

![Tool path from above](images/tcp_path.png)

This graph is a view from above, like a map of the cell. Each line shows where the vacuum cup travelled and has the colour of the pail it leads to. The black dot is the pick point and the orange dot is the robot base.

- **Three straight lines:** the cup moves in a straight line from the pick point to each pail and returns along the same line.
- **Line length:** the horizontal distance is 0.57 m to the white pail, 0.82 m to the blue pail and 1.06 m to the yellow pail. This is why the yellow pail has the longest cycle.
- **Lines on top of each other:** the graph contains every cycle of the run, but only three lines are visible because the arm repeats the same paths.

The up and down movement at the pick point cannot be seen, because the view is from directly above.

### Discussion

- **Efficiency:** the belt was stopped for about 45% of the time after the first pick. The cycle is longer for the farther pails, so the robot sets the pace, not the conveyor.
- **Precision:** every helmet reached the correct pail. The 0.002 mm figure shows that the calculation agrees with the simulation. It is not the accuracy of a real robot.
- **Production speed:** 3600 ÷ 4.23 gives about 850 helmets per hour. The tool reached 1.1 m/s.
- **Possible improvement:** the joints still have spare speed, but a real cell would first need a check of suction strength and motor load at this pace. Each pail receives about 5 helmets per minute, so full pails must be changed regularly.

## 11. Advantages, disadvantages and other issues

| Advantages | Disadvantages |
|---|---|
| Repeats the same motion without fatigue | High purchase and installation cost |
| Steady, predictable cycle time | Needs trained staff to program and maintain it |
| Keeps people away from hot, moving machinery | One fault stops the whole cell |
| Can be reprogrammed for new products | More robot than needed for such a light part |

**Safety.** A real cell needs interlocked guarding, emergency stops and a risk assessment, for example following ISO 10218.

**Employment.** Automation removes repetitive sorting work but creates a need for operators and technicians, so retraining matters.

**Limits of this simulation**

- The helmet is attached to the vacuum cup by the program, so suction force and slipping are not modelled.
- Colour is read directly from the object. A real cell would need a camera or colour sensor and suitable lighting.
- The scene joints do not use the KR16 axis limits, and the arm is a scaled model.
- Helmets overlap inside the pails and pass through the pails and floor, so the number each pail can hold is not realistic. The programmed drop height needs correcting.

## 12. Conclusion

All three objectives were met within the simulation.

The project shows a KUKA KR16 sorting safety helmets by colour in a simulated production cell. All 134 helmets in the test were sorted correctly, at an average of 4.2 s each. The DH model matched the simulated tool position, and the inverse kinematics recovered the original joint angles. The cell sorts two helmets in 8.4 s on average, within its 10 s target. Suction, vision and joint limits should be added before using the results to plan a real cell.

---

## Declaration of AI assistance

Claude AI was used to help analyse the simulation data, check the kinematics calculations, build the 3D viewer and write this page. The project team is responsible for checking and understanding the work submitted.

## Credits

- KUKA KR16 CAD and STL parts: downloaded model; the IGES file names its author as "maher".
- `kr16_2.urdf`: generated from the `kr16_2` xacro files of the ROS-Industrial KUKA packages.
- Helmet mesh: "safety-helmet type viking 2020", downloaded model.
- Conveyor, vacuum cup and supervisor figure: CoppeliaSim model library.
- UKM logo: property of Universiti Kebangsaan Malaysia, used here to identify the university. Image from [Wikipedia](https://en.wikipedia.org/wiki/File:Universiti_Kebangsaan_Malaysia_Full_Logo.png).

KUKA is a trademark of its owner. This is a student project and is not affiliated with KUKA.

## References

1. Coppelia Robotics, *CoppeliaSim*. https://www.coppeliarobotics.com/
2. ROS-Industrial, *kuka_experimental*. https://github.com/ros-industrial/kuka_experimental
3. J. Denavit and R. S. Hartenberg, "A kinematic notation for lower-pair mechanisms based on matrices," *Journal of Applied Mechanics*, vol. 22, pp. 215-221, 1955.
4. ISO 10218, *Robotics: Safety requirements for industrial robots*.
5. KKMM4833 Manufacturing Automation, project brief and lecture notes.
6. Safetyware, "Safety Helmet Colour Codes: Roles and Site Guide." https://safetyware.com/the-meaning-of-different-colors-of-safety-helmets-a-guide-to-workplace-identification-and-safety/
7. M. Claassen, *A reconfigurable manufacturing system for thermoplastic fibre-reinforced composite parts: a feasibility assessment*, MEng thesis, Stellenbosch University, 2015. http://hdl.handle.net/10019.1/97045
8. S. A. Khan, T. Z. Anika, N. Sultana, F. Hossain and M. N. Uddin, "Color Sorting Robotic Arm," *2019 International Conference on Robotics, Electrical and Signal Processing Techniques (ICREST)*, pp. 507-510, 2019. https://doi.org/10.1109/icrest.2019.8644167
9. A. Bhapkar, M. Pawaskar and A. Raut, "Color Sorting Pick Up and Drop Robotic Arm," *2024 IEEE 9th International Conference for Convergence in Technology (I2CT)*, pp. 1-6, 2024. https://doi.org/10.1109/i2ct61223.2024.10544011
