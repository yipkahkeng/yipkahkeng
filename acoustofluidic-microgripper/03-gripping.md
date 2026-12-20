# 3 · Gripping

[← Back to project overview](README.md)

**Drive signal:** 9 kHz, 40 Vpp

## The test

A small **spherical bead** stands in for a biological cell or other micro-scale target. The bead drifts freely towards the gap between the two blocks of the wire-hinge end-effector. This simulates a cell either moving towards the gripper on its own or being placed in the gap before the gripper closes.

## Grasping

<img src="gripping.gif" width="600">

*The end-effector closing around the bead under acoustic excitation*

When the signal generator is switched on at **9 kHz and 40 Vpp**, the two blocks rotate inward around the copper-wire hinge and close on the bead.

<img src="gripping-sequence.jpg" width="700">

*Grasping sequence: before, during and after closure (scale bar: 1 mm)*

The middle frame shows an intermediate stage, with a small gap left between the blocks and the bead just before full closure. The sequence confirms:
- reliable open–close actuation
- successful physical grasping of the target
- symmetric motion about the copper-wire hinge, with no structural interference

## Matches the simulation

Before testing, I simulated the grasping motion in **SolidWorks**.

<img src="gripping-simulation.jpg" width="700">

*SolidWorks motion simulation of the grasping sequence*

The physical test closely matched it: the same smooth inward rotation of both blocks, the same partial-closure stage with a small residual gap, and the same contact between the blocks and the target. **The simulation correctly predicted how the real gripper behaves.**

## Full video

[▶ Download the full-quality video](gripping.mp4)
