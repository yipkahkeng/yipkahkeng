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

## What this project taught me

- Setting up and debugging lab hardware until it gives repeatable results
- Using measurements to find *why* a design fails, then changing the design to fix it
- Turning experimental footage into clear, quantitative results

> Only material cleared for public release is included here.
Page 2: name it acoustofluidic-microgripper/1-fabrication/README.md
markdown
# 1 · Fabrication

[← Back to project overview](..)

## Design

![CAD design](design.jpg)

[One or two sentences: what the structure is, where the bubbles are trapped, rough size.]

## Printing

Parts were printed on a **BMF nanoArch S130** (projection micro-stereolithography, PμSL):
- 10 μm layer thickness
- 2 μm optical resolution

![Printed parts](printed-parts.jpg)

## Post-processing

IPA immersion → ultrasonic cleaning → UV curing

![Close-up of printed structures](close-up.jpg)

## Redesign: claw → wire-hinge

- **Prototype 1: claw-like gripper.** Failure mode: [what went wrong]
- **How I found it:** [what the high-speed footage showed]
- **Prototype 2: wire-hinge.** Two 3D-printed modules connected by a thin copper wire, which acts as a flexible hinge. [Why it works better.] → stable, repeatable open–close without significant structural deformation

![Wire-hinge structures](wire-hinge.jpg)

## Equipment

![Equipment](equipment.jpg)
Page 3: name it acoustofluidic-microgripper/2-open-close/README.md
markdown
# 2 · Open–close motion

[← Back to project overview](..)

![Open–close demo](demo.gif)

**Drive signal:** 9.0 – 9.2 kHz, 40 Vpp

## Second view

![Open–close, second view](demo-2.gif)

## What happens

The gripper opens and closes steadily while the signal is applied. [Add: how fast, how repeatable, what happens outside this frequency range.]

## Frame sequence

![Open–close frame sequence](sequence.jpg)

[Caption: what each frame shows, e.g. t = 0 ms, 5 ms, 10 ms …]

## Full video

[▶ Video 1](open-close.mp4) · [▶ Video 2](open-close-2.mp4)
Page 4: name it acoustofluidic-microgripper/3-gripping/README.md
markdown
# 3 · Gripping

[← Back to project overview](..)

![Gripping demo](demo.gif)

**Drive signal:** [frequency, voltage]

## What happens

The gripper closes around a micro-object, holds it, and releases it on demand. [Add: what the object is, its size, how release is triggered.]

## Frame sequence

![Gripping frame sequence](sequence.jpg)

[Caption: what each frame shows, e.g. t = 0 ms, 5 ms, 10 ms …]

## Full video

[▶ Download the full-quality video](gripping.mp4)
Page 5: name it acoustofluidic-microgripper/4-displacement/README.md
markdown
# 4 · Displacement

[← Back to project overview](..)

![Displacement demo](demo.gif)

**Drive signal:** 12.3 kHz and 13.5 kHz

## What happens

Tuning the drive frequency moves the gripper to different positions. [Add: what changes between 12.3 and 13.5 kHz, distance moved.]

## Frame sequence

![Displacement frame sequence](sequence.jpg)

[Caption: what each frame shows, e.g. t = 0 ms, 5 ms, 10 ms …]

## Full video

[▶ Download the full-quality video](displacement.mp4)
Page 6: name it acoustofluidic-microgripper/5-rotation/README.md
markdown
# 5 · Rotation

[← Back to project overview](..)

![Rotation demo](demo.gif)

**Drive signal:** 14 kHz

## What happens

At 14 kHz the gripper rotates in place. [Add: rotation speed or direction, if measured.]

## Frame sequence

![Rotation frame sequence](sequence.jpg)

[Caption: what each frame shows, e.g. t = 0 ms, 5 ms, 10 ms …]

## Full video

[▶ Download the full-quality video](rotation.mp4)
