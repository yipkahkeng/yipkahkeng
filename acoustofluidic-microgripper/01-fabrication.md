# 1 · Fabrication

[← Back to project overview](README.md)

## Final design

The final end-effector is a **functional-block design**: two 3D-printed modules connected by a thin copper wire, which acts as a flexible hinge.

<img src="final-design.jpg" width="600">

*CAD model of the final end-effector and its STL file*

## Printing

The modules were printed on a **BMF nanoArch S130** using projection micro-stereolithography (PμSL):
- 10 μm layer thickness
- 2 μm optical resolution

## Post-processing

IPA immersion → ultrasonic cleaning → UV curing

<img src="close-up.jpg" width="500">

*Printed modules under the microscope. The red grids mark where the opening of the square bubble cavities are.*

---

## How I got there: the first prototype failed

### Prototype 1: claw-like end-effector

<img src="claw-prototype.jpg" width="600">

*(a) CAD model and STL file of the claw-like prototype; (b) printed claw under the microscope*

### Failure analysis

Testing showed three major problems:

1. **Equal-sized bubble cavities** caused unwanted rotational oscillation instead of gripping.
2. **Small cavities** produced too little acoustic force to clamp effectively.
3. **When the signal was switched off**, the trapped bubbles migrated and merged at the centre of the structure, so the gripper didn't behave the same way each time.

<img src="bubble-merge.jpg" width="500">

*Bubbles migrating and merging at the structure centre after signal shutdown*

These issues made the claw design unsuitable for reliable micromanipulation.

### Prototype 2: wire-hinge, the final design

I redesigned the end-effector with four changes, each aimed at one of the failures:

- **Deeper bubble cavities.** The original cavities were too shallow, so bubbles escaped when the frequency was tuned. Deeper cavities keep the bubbles trapped, so they no longer migrate and merge. *(fixes problem 3)*
- **Larger bubbles** generate a stronger acoustic force, which gives enough clamping force to grip. *(fixes problem 2)*
- **Symmetric modules facing each other.** At the tuned frequency, the bubbles attract each other, so the two halves snap shut together instead of oscillating sideways. *(fixes problem 1)*
- **A simpler design:** two modules instead of a complex claw, with fewer things that can go wrong.

A **thin copper wire** joins the other end of the two modules and acts as a hinge, so the gripper opens and closes around a fixed pivot.

<img src="wire-hinge.jpg" width="600">

**Result:** stable, controllable and repeatable open–close motion without significant structural deformation.
