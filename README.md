# Aerial Cleaning Drone

An aerial drone fitted with a **3-DOF robotic arm mounted below it**, designed to clean high or hard-to-reach surfaces that people or ground-based machines find difficult to access.

The pilot flies the drone to the cleaning location and holds position. From there, the arm takes over the cleaning work, either under manual control or by running a predefined motion sequence.

---

## Demo Video

<!--
Choose ONE of the options below and delete the other.

OPTION A: Video hosted on YouTube (works everywhere).
Replace VIDEO_ID with your YouTube video ID, e.g. dQw4w9WgXcQ.
-->
[![Aerial Cleaning Drone demo](https://img.youtube.com/vi/VIDEO_ID/maxresdefault.jpg)](https://www.youtube.com/watch?v=VIDEO_ID)

<!--
OPTION B: Video uploaded directly to GitHub.
Edit this README on github.com, drag and drop your .mp4 into the editor,
and GitHub will insert a link that plays inline. Paste that link on its own line here.
-->

---

## Project Status

| Part | Description | Status |
|------|-------------|--------|
| MATLAB kinematic modelling | Forward/inverse kinematics and simulation of the 3-DOF arm | Completed |
| Arm–wall interaction study | Studying arm reach and behaviour against flat and tilted walls, and how arm motion affects drone dynamics | In progress |
| GUI-based arm control | Pilot interface for manual arm control and predefined cleaning sequences | See `matlab files/README.md` |

---

## How It Works

1. **Fly** – The pilot manually flies the drone to the target area and holds its position.
2. **Deploy** – The 3-DOF arm, hanging below the drone, reaches toward the surface.
3. **Clean** – The pilot either:
   - controls the arm manually through the GUI, or
   - runs a predefined sequence of motions (for example, a lawn-mower sweep across the surface).

---

## Repository Contents
 
```
AerialCleaningDrone/
├── CAD files/
│   ├── SolidWorks/            # SolidWorks part and assembly files
│   ├── URDF/                  # Robot model (URDF) exported from SolidWorks
│   └── STL/                   # STL meshes
├── images/                    # Photos, diagrams and figures
├── software/
│   ├── matlab files/          # Current work: MATLAB kinematic model and GUI
│   │   └── README.md          # Detailed documentation for the MATLAB work and GUI
│   └── python/                # Earlier work: Python code
├── PART1_README.md            # README for the previous work
└── README.md                  # This file (current work)
```

> Adjust the structure above to match your repository layout.

---

## Arm Kinematic Model (MATLAB)

The kinematic simulation models the arm reaching a wall and cleaning it with a lawn-mower trajectory. It is mainly used to answer: *how far can the arm reach, and how does it behave if the wall is tilted?*

### Robot

| Parameter | Value |
|-----------|-------|
| Degrees of freedom | 3 |
| Joints | `rotate_base_joint`, `arm_joint`, `forearm_joint` |
| Coxa (base offset) | 0.05 m |
| Link 1 (femur) | 0.25 m |
| Link 2 (tibia) | 0.22 m |

The arm geometry follows a coxa–femur–tibia layout: the base joint rotates the arm toward the target, and the shoulder and forearm joints position the end point in the resulting vertical plane through a two-link inverse kinematics solution.

### What the simulation does

- Imports the robot from the URDF file using MATLAB's Robotics System Toolbox.
- Generates a **lawn-mower cleaning trajectory** defined in the wall's local coordinates (X along the wall, Z as height).
- Places the wall at an adjustable distance (`wallY`) and **tilts it about the X, Y and Z axes**.
- Maps the trajectory onto the tilted wall and solves the inverse kinematics for every point.
- **Skips and reports points that are unreachable**, giving a direct view of the arm's usable reach.
- Animates the arm, the target point, the trail and the wall in 3D, while displaying the joint angles live.

### Adjustable parameters

| Parameter | Meaning |
|-----------|---------|
| `wallY` | Wall distance along Y at the wall centre (m) |
| `wallRotX_deg`, `wallRotY_deg`, `wallRotZ_deg` | Wall orientation about its centre (degrees) |
| `xMin`, `xMax`, `zMin`, `zMax` | Extent of the cleaning area on the wall (m) |
| `rowSpacing` | Spacing between lawn-mower passes (m) |
| `pointsPerPass` | Number of points per pass |
| `ikOffsetY`, `ikOffsetZ` | Offset between the URDF base frame and the shoulder pivot used in the IK |
| `offset*_deg` | Optional joint angle offsets (not needed if servos are calibrated to the IK) |

The wall position and rotation can also be edited **live in the GUI** while the simulation is running.

---

## Requirements

- MATLAB (with **Robotics System Toolbox**, for `importrobot` and `show`)
- The robot URDF file from the `CAD Files/URDF` folder

---

## Getting Started

1. Clone or download this repository.
2. Open the simulation script in MATLAB.
3. Update the URDF path at the top of the script (Module 1) so that it points to the URDF on your machine:
   ```matlab
   robot = importrobot('path/to/Assembly_arm_base_below.SLDASM.urdf');
   ```
4. Adjust the wall and trajectory parameters if needed.
5. Run the script. The animation starts automatically, and the wall settings can be changed in the figure window.

---

## Known Limitations / Notes

- The IK joint-angle conventions (zero positions and axis directions) must match those of the URDF. They should be verified whenever the CAD model changes.
- The forearm angle currently uses an `asin` relation. A standard law-of-cosines solution would use `acos`, so this should be checked against the URDF zero-angle convention.
- The current model is **purely kinematic**. Drone dynamics, such as the reaction forces and moments of the arm on the airframe, are part of the ongoing arm–wall interaction study.

---

## Roadmap

- [x] Kinematic model of the 3-DOF arm
- [x] Lawn-mower trajectory on flat and tilted walls
- [ ] Arm–wall interaction analysis
- [ ] Effect of arm motion and wall contact on drone dynamics
- [ ] GUI-based manual control and predefined motion sequences on hardware

---

## More Information

Detailed documentation for the GUI-based arm control, is available in:

**[`PART1_README.md`](PART1_README.md)**