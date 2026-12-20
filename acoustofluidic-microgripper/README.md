Acoustofluidic Micro-Gripper End-Effectors, Sound-driven micro-grippers that open, close, rotate and release micro-objects, with no wires or motors on the gripper itself.

National Defence Science and Technology Park, Haidian District, Beijing Municipality · Nov 2025 – Jun 2026

<!-- Put your best GIF here: gripper opening and closing at ~9.1 kHz -->

Gripper open-close demo

The idea

At the micro scale, ordinary grippers are hard to build and hard to drive. This project uses sound instead: a piezoelectric actuator excites microbubbles trapped in a 3D-printed structure, and their oscillation moves the gripper. Different drive frequencies give different behaviours, so one input signal can select grip, move, rotate or release.

Results
Function	Drive frequency	Notes
Stable open–close	9.0 – 9.2 kHz	40 Vpp
Frequency-tunable positioning	12.3 kHz, 13.5 kHz	[what changed between the two]
In-situ rotation	14 kHz	[e.g. rotation speed, if measured]
On-demand release	[frequency / method]	
<!-- Optional: 2–3 still frames or a plot of bubble oscillation / displacement vs. frequency -->
What is done

1. Fabrication

Printed micro-scale parts on a BMF nanoArch S130 (PμSL): 10 μm layers, 2 μm optical resolution
Post-processing: IPA immersion → ultrasonic cleaning → UV curing

2. Test rig: built and operated

Signal generator → piezoelectric actuator → sample chamber
Optical microscope + high-speed camera to capture bubble oscillation and structural motion
[Add a photo or simple diagram of the setup: test-rig.jpg]

3. Testing, failure analysis and redesign

Prototype 1: claw-like gripper. Failure mode: [what went wrong, e.g. inconsistent closing / bubble loss / jaw stuck]
Diagnosis: [how you worked it out from the high-speed footage]
Prototype 2: wire-hinge design. [why it fixed the problem] → more reliable open–close
What this project taught me
Setting up and debugging lab hardware until it gives repeatable results
Using measurements to find why a design fails, then changing the design to fix it
Turning experimental footage into clear, quantitative results
What's in this folder
README.md: this page
open-close.gif, test-rig.jpg: demo clip and setup photo
[any other photos, GIFs, scripts or a poster PDF, if allowed]
