# NAO RoboCup Goalkeeper

**A NAO V6 humanoid goalkeeper that sees an incoming shot with its own cameras, predicts where the ball is going, steps sideways to intercept it, makes a save and recovers.**

Robotics Team Design Project · MSc Robotics & AI, University of Glasgow · Webots simulation

> 🚧 **Status: Semester 1 complete.** The goalkeeper works as a standalone demo. Semester 2 (from Jan 2027) will integrate it into the team's full 2v2 and subsequently 4v4 match, then progressing into the hardware part.

<img src="goalkeeper-save.gif" width="600">

*The goalkeeper tracking a shot, stepping across and making a save*

---

## My role

I **own the goalkeeper** and worked on **striker behaviour** in a team building RoboCup-style robot soccer.

- **Goalkeeper:** developed and tested on its own first, so its movement, ball detection and saving behaviour could be checked before joining the team simulation. This is the part shown here.
- **Integration (in progress):** started combining teammates' modules into one 2v2 match and fixing integration issues between them. This continues in Semester 2.

## How it works

**See → Predict → Move → Save → Recover**

1. **See:** the NAO's upper and lower cameras detect the ball by colour and estimate its position on the pitch.
2. **Predict:** from several camera observations, it works out where the ball will cross the goal line.
3. **Move:** it sidesteps continuously towards that point, using **GPS feedback** to stop in the right place (closed-loop control).
4. **Save:** when the lower camera sees the ball close and in line, it drops into a forward-leaning crouch with both arms reaching for the ball.
5. **Recover:** it stands back up and gets ready for the next shot.

**Realistic by design:** the goalkeeper only knows what its own cameras see. The shooting script launches the ball but never tells the goalkeeper where it is, and the robot is never teleported. All of its movement comes from its own leg motors.

## Engineering details

- **Custom sidestep gait:** built from NAO's original sidestep motion and mirrored for both directions, with every joint kept inside the robot's motor position and speed limits
- **Offline checks:** a script verifies motion limits and logic before running the full physics simulation
- **Iterative tuning:** the crouch, save and recovery motions were adjusted over many Webots test runs
- **Two-shot demo:** two incoming shots, with recovery in between

## Run it

**Requirements:** Webots R2025a · Python 3 · Windows PowerShell

1. Download or clone this folder, keeping the folder structure.
2. Open it in VS Code and, in a terminal, run:
