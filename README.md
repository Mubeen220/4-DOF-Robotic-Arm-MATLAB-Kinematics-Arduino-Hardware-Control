<h1 align="center">4-DOF Robotic Arm</h1>

<p align="center"><img src="docs/images/banner.svg" width="100%" alt="Animated four-joint robotic arm: modelled with forward kinematics, built by hand and driven by four knobs"></p>

<p align="center">
  <img src="https://img.shields.io/badge/Arduino%20UNO-00979D?style=for-the-badge&logo=arduino&logoColor=white" alt="Arduino UNO">
  <img src="https://img.shields.io/badge/MATLAB-0076A8?style=for-the-badge" alt="MATLAB">
  <img src="https://img.shields.io/badge/Robotics%20Toolbox-B45309?style=for-the-badge" alt="Robotics Toolbox">
  <img src="https://img.shields.io/badge/Cost-PKR%202%2C820-334155?style=for-the-badge" alt="Cost PKR 2,820">
</p>

<p align="center">
  <a href="#demo"><b>Demo</b></a> ·
  <a href="#how-it-works"><b>How it works</b></a> ·
  <a href="#kinematics"><b>Kinematics</b></a> ·
  <a href="#matlab-and-the-robotics-toolbox"><b>MATLAB</b></a> ·
  <a href="#build-it"><b>Build it</b></a> ·
  <a href="docs/project-report.pdf"><b>Report</b></a>
</p>

A low-cost robotic arm with four servo joints, each controlled live by its own knob. The project covers the whole path from theory to hardware: a Denavit–Hartenberg model, forward kinematics in MATLAB, and a working arm made from wooden sticks and cardboard.

## Demo

### Watch the walkthrough (1 min)

<p align="center"><a href="https://cdn.jsdelivr.net/gh/Mubeen220/4-DOF-Robotic-Arm-MATLAB-Kinematics-Arduino-Hardware-Control@main/media/videos/robotic-arm-demo.mp4"><img src="docs/images/video-poster.jpg" width="100%" alt="Play the captioned walkthrough video"></a></p>

It has on-screen captions and no sound. The 43-second hardware clip is [here](https://cdn.jsdelivr.net/gh/Mubeen220/4-DOF-Robotic-Arm-MATLAB-Kinematics-Arduino-Hardware-Control@main/media/videos/hardware-demo.mp4).

### Quick look

<table>
  <tr>
    <td align="center" width="33%"><img src="docs/images/motion-control.gif" width="100%" alt="Turning the knobs moves the arm"><br><b>Knob control</b></td>
    <td align="center" width="33%"><img src="docs/images/motion-tilt.gif" width="100%" alt="The arm lowers and the scoop tilts"><br><b>Lower and tilt</b></td>
    <td align="center" width="33%"><img src="docs/images/motion-rotate.gif" width="100%" alt="The arm rotates on its base"><br><b>Base rotation</b></td>
  </tr>
</table>

## How it works

<p align="center"><img src="docs/images/wiring.svg" width="100%" alt="Wiring diagram: potentiometers on A0 to A3, servos on pins 6, 9, 10 and 11, separate 5 V servo supply, common ground"></p>

1. **Turn a knob.** Each potentiometer gives the Arduino a voltage, read as a number from 0 to 1023.
2. **Convert it.** The sketch maps that number to an angle from 0° to 179°.
3. **Move the joint.** The matching servo turns to that angle, so the arm follows your hand.

| Knob | Input | Servo signal pin |
|:---:|:---:|:---:|
| 1 | A0 | D6 |
| 2 | A1 | D9 |
| 3 | A2 | D10 |
| 4 | A3 | D11 |

> **Power:** run the servos from a separate 5 V supply, not the Arduino's 5V pin. Four servos can draw more current than the board can give. Connect all the grounds together.

## Kinematics

<p align="center"><img src="docs/images/kinematics.svg" width="100%" alt="Side view of the arm at joint angles 10, 15, 20 and 25 degrees with the tool at x 204.7, y 36.1, z 286.5 mm"></p>

<table>
  <tr>
    <td width="45%"><img src="docs/images/joint-frames.png" width="100%" alt="Coordinate frames of the four joints"></td>
    <td width="55%">

| Joint | a (mm) | α | d (mm) | θ |
|:---:|:---:|:---:|:---:|:---:|
| 1 | 0 | 90° | 145 | θ₁ |
| 2 | 90 | 0° | 0 | θ₂ |
| 3 | 108 | 0° | 0 | θ₃ |
| 4 | 65 | 0° | 0 | θ₄ |

Standard Denavit–Hartenberg parameters

</td>
  </tr>
</table>

Multiplying the four joint transforms gives the tool position, where $\theta_{23} = \theta_2 + \theta_3$ and $\theta_{234} = \theta_2 + \theta_3 + \theta_4$:

$$r = 90\cos\theta_2 + 108\cos\theta_{23} + 65\cos\theta_{234}$$

$$x = r\cos\theta_1 \qquad y = r\sin\theta_1 \qquad z = 145 + 90\sin\theta_2 + 108\sin\theta_{23} + 65\sin\theta_{234}$$

For θ = (10°, 15°, 20°, 25°), the tool is at **x = 204.7, y = 36.1, z = 286.5 mm**. The MATLAB script also calculates the position Jacobian, which links joint speeds to tool speed.

## MATLAB and the Robotics Toolbox

The arm was simulated in MATLAB with Peter Corke's [Robotics Toolbox](https://petercorke.com/toolboxes/robotics-toolbox/), which builds a robot from its Denavit–Hartenberg table, calculates its pose and draws it in 3D.

<table>
  <tr>
    <td align="center" width="50%"><img src="docs/images/toolbox-plot.png" width="100%" alt="Robotics Toolbox 3D plot of the arm in MATLAB"><br><b>The arm in the Robotics Toolbox</b><br>MATLAB plot from the project</td>
    <td align="center" width="50%"><img src="docs/images/model-animation.gif" width="100%" alt="Animated 3D model of the arm with live joint angles and tool position"><br><b>The same model in motion</b><br>Animation drawn in Python from the same DH table</td>
  </tr>
</table>

The whole model takes a few lines:

```matlab
L(1) = Link([0 145   0 pi/2]);   % base        [theta d a alpha]
L(2) = Link([0   0  90    0]);   % shoulder
L(3) = Link([0   0 108    0]);   % elbow
L(4) = Link([0   0  65    0]);   % wrist
arm  = SerialLink(L, 'name', '4-DOF arm');

q = deg2rad([10 15 20 25]);      % the toolbox expects radians
T = arm.fkine(q)                 % tool pose
arm.plot(q)                      % 3D view
```

| Toolbox function | What it does here |
|---|---|
| `Link` | Describes one joint and link from a row of the DH table |
| `SerialLink` | Joins the four links into one robot |
| `fkine` | Calculates the tool pose from the joint angles |
| `plot` | Draws the arm in 3D |

<details>
<summary><b>More MATLAB plots: early versions of the model</b></summary>

| View 1 | View 2 |
|:---:|:---:|
| <img src="docs/images/toolbox-early-view-1.png" width="400" alt="Early toolbox model, first view"> | <img src="docs/images/toolbox-early-view-2.png" width="400" alt="Early toolbox model, second view"> |

These use earlier link dimensions than the final model.

</details>

<details>
<summary><b>Degrees and radians: a correction to the report</b></summary>

<p align="center"><img src="docs/images/toolbox-output.png" width="420" alt="Original fkine output in MATLAB"></p>

This is the original `fkine` output, and the plot above shows the same pose. The angles 10, 15, 20 and 25 were meant as degrees, but the toolbox read them as radians, which gave (191.2, 124.0, 137.5). With `deg2rad`, the position is (204.7, 36.1, 286.5) mm.

Both results were reproduced with an independent calculation in Python. The updated script itself has not yet been run in MATLAB. The Jacobian in the report should also be replaced by the one in the script.

</details>

## Build it

<table>
  <tr>
    <td width="42%"><img src="docs/images/prototype.jpg" width="100%" alt="The finished arm with Arduino UNO, breadboard and four potentiometers"></td>
    <td width="58%">

| Part | Qty | Price (PKR) |
|---|:---:|---:|
| Arduino UNO | 1 | 1,300 |
| Micro servo motors | 4 | 1,200 |
| Potentiometers | 4 | 150 |
| Wooden sticks | – | 80 |
| Connecting wires | – | 50 |
| Potentiometer knobs | 4 | 40 |
| **Total** | | **2,820** |

You also need cardboard, a breadboard and a 5 V supply for the servos.

</td>
  </tr>
</table>

**Run the arm**
1. Wire it as shown in the [diagram](#how-it-works).
2. Set all the knobs near the middle, so the arm doesn't jump when it starts.
3. Open [`arduino/Arm_Robot/Arm_Robot.ino`](arduino/Arm_Robot/Arm_Robot.ino) in the Arduino IDE and upload it. The `Servo` library is the only one needed.

**Run the kinematics**
1. Open [`matlab/forward_kinematics.m`](matlab/forward_kinematics.m) in MATLAB and run it.
2. Change `theta` to try other poses (in degrees).
3. For the 3D plot, install Peter Corke's [Robotics Toolbox](https://petercorke.com/toolboxes/robotics-toolbox/). Without it, the script skips the plot.

<details>
<summary><b>Repository structure</b></summary>

```
├── arduino/Arm_Robot/     # Arduino sketch: four knobs to four servos
├── matlab/                # Forward kinematics and Jacobian
├── docs/
│   ├── project-report.pdf
│   ├── images/            # Photos, diagrams and demo GIFs
│   └── archive/           # An unused Bluetooth wiring idea
└── media/videos/          # Captioned walkthrough and hardware clip
```

</details>

## Limitations and next steps

- **No position feedback to the controller.** Adding joint sensors would show the real arm position.
- **Manual control only.** Inverse kinematics would let the arm move to a chosen point.
- **Light structure.** 3D-printed links and a powered gripper would let it lift real objects.
- **Not yet compared.** The next test is measuring the real tool position against the model.

## Team

**Muhammad Mubeen Rubbani** ([@Mubeen220](https://github.com/Mubeen220): kinematics, MATLAB simulation, fabrication, testing) and **Muhammad Junaid** (design, Arduino programming, kinematics). Robotics course project, supervised by Dr. Neelum Yousaf, Department of Mechatronics Engineering, Air University, Islamabad.
