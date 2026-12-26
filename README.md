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
  <a href="#build-it"><b>Build it</b></a> ·
  <a href="docs/project-report.pdf"><b>Report</b></a>
</p>

A low-cost robotic arm with four servo joints, each controlled live by its own knob. The project covers the whole path from theory to hardware: a Denavit–Hartenberg model, forward kinematics in MATLAB, and a working arm made from wooden sticks and cardboard.

## Demo

### Watch the walkthrough (1 min)

<p align="center"><a href="https://cdn.jsdelivr.net/gh/Mubeen220/4-DOF-Robotic-Arm-MATLAB-Kinematics-Arduino-Hardware-Control@main/media/videos/robotic-arm-walkthrough.mp4"><img src="docs/images/video-poster.jpg" width="100%" alt="Play the captioned walkthrough video"></a></p>

It has on-screen captions and no sound. The uncut 43-second hardware clip is [here](https://cdn.jsdelivr.net/gh/Mubeen220/4-DOF-Robotic-Arm-MATLAB-Kinematics-Arduino-Hardware-Control@main/media/videos/hardware-demo.mp4).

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

<details>
<summary><b>Correction to the original report</b></summary>

The report and the first version of the script give the position as (191.2, 124.0, 137.5). The joint angles were written in degrees, but the Robotics Toolbox reads angles in radians, so that result belongs to a different pose. Reading the same numbers as radians reproduces the old matrix to four decimals. The script now converts the angles. The Jacobian in the report should also be replaced by the one in the script.

| Original toolbox plot | Original output |
|:---:|:---:|
| <img src="docs/archive/original-toolbox-plot.png" width="380" alt="Original toolbox plot"> | <img src="docs/archive/original-toolbox-output.png" width="380" alt="Original output matrix"> |

The corrected position and Jacobian were checked with an independent calculation in Python. The updated script itself has not yet been run in MATLAB.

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
│   └── archive/           # Early plots and an unused Bluetooth wiring idea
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
