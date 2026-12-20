# Acoustofluidic Micro-Gripper End-Effectors

**A sound-driven micro-gripper that grips, moves, rotates and releases microscopic objects, controlled only by changing the acoustic frequency.**

National Defence Science and Technology Park, Beijing · Nov 2025 – Jun 2026

![Open-close demo](2-open-close/demo.gif)

---

## Overview

This project develops a **flexible acoustofluidic micro-gripper** for precise manipulation of microscopic objects. It uses **microbubble resonance** and **secondary Bjerknes forces** to manipulate objects without contact.

The key idea is a **wire-hinge** design: two 3D-printed modules connected by a thin copper wire. Changing the acoustic excitation frequency lets the same end-effector:

- **Open and close** for stable micro-grasping
- **Move** objects to different positions
- **Rotate** grasped objects in situ
- **Release** objects on demand

Experiments showed each function at its own drive frequency. The end-effector performed stable, controllable and repeatable micromanipulation without significant structural deformation.

**Potential applications:** single-cell manipulation, embryo handling, targeted drug delivery and precision micro-assembly.

## The project in 6 parts

| # | Part | What it shows |
|---|---|---|
| 1 | [**Fabrication**](01-fabrication.md) | Design, PμSL micro 3D printing, post-processing, claw → wire-hinge redesign |
| 2 | [**Open–close motion**](02-open-close.md) | Stable, repeatable opening and closing |
| 3 | [**Gripping**](03-gripping.md) | Grabbing a micro-object |
| 4 | [**Particle displacement**](04-displacement.md) | Moving the object to different positions by tuning frequency |
| 5 | [**Rotation**](05-rotation.md) | Rotating the grasped object in place |
| 6 | [**Release**](06-release.md) | Frequency-triggered release |

Click a part to see its videos and details.

## Test rig

The test rig lets me drive the wire-hinge end-effector acoustically and watch it move in real time.

**Signal chain:** signal generator → high-voltage amplifier → piezoelectric disc → water → end-effector

**Imaging:** inverted optical microscope + high-speed camera

The prototype sits underwater above the piezoelectric disc. The disc applies controlled acoustic excitation, and the microscope and high-speed camera record the micro-scale structure, bubble oscillation and gripper motion.

![Test rig](test-rig.jpg)

**(a)** Computer running the camera software, with a live view of the end-effector  
**(b)** Inverted optical microscope with the high-speed camera  
**(c)** [Micromanipulator / holder used to position the prototype]  
**(d)** Microscope stage: the piezoelectric disc and the water-filled sample area holding the end-effector  
**(e)** Signal generator (top) and high-voltage amplifier (bottom), which drive the piezoelectric disc

## What this project taught me

- Setting up and debugging lab hardware until it gives repeatable results
- Using measurements to find why a design fails, then changing the design to fix it
- Turning experimental footage into clear, quantitative results
