#!/usr/bin/env python3
"""Two physics-only shots from the original first and third attempts.

Only the ball is placed/re-launched by the supervisor. The keeper receives no
shot coordinates or target messages, and must track the ball with its camera.
"""
from controller import Supervisor

sim = Supervisor()
dt = int(sim.getBasicTimeStep())
ball = sim.getFromDef('BALL')
keeper = sim.getFromDef('PLAYER_RED_0')
if ball is None or keeper is None:
    raise RuntimeError('clean_shot world must contain DEF BALL and DEF PLAYER_RED_0')

# The previous test used (1.10, 0.29). This is about 7% quicker.
# Keep the first and centre attempts; remove the second shot (at 14.20 s).
SHOTS = [
    {'name': 'LEFT',   'at': 5.20,  'position': [1.65, -0.95, 0.07], 'velocity': [1.18, 0.31, 0., 0., 0., 0.]},
    {'name': 'CENTRE', 'at': 23.20, 'position': [1.65,  0.00, 0.07], 'velocity': [1.18, 0.00, 0., 0., 0., 0.]},
]
RESET_LEAD = 1.40  # seconds between positioning the next ball and launching it
GOAL_LINE_X = 4.50
LAST_PRINT = -1.0
shot_index = 0
placed_index = -1
fired_index = -1
previous_x = None
blocked = False
finished = False

print('[CLEAN SHOT] two-shot camera-only goalkeeper challenge; speed 1.18 m/s', flush=True)
while sim.step(dt) != -1:
    t = sim.getTime()
    if shot_index >= len(SHOTS):
        continue
    shot = SHOTS[shot_index]
    preparation_time = 0.0 if shot_index == 0 else shot['at'] - RESET_LEAD
    if placed_index != shot_index and t >= preparation_time:
        ball.getField('translation').setSFVec3f(shot['position'])
        ball.resetPhysics()
        placed_index = shot_index
        previous_x = None
        blocked = False
        finished = False
        print('[CLEAN SHOT %d/2] %s placed at (%.2f,%+.2f)' %
              (shot_index + 1, shot['name'], shot['position'][0], shot['position'][1]), flush=True)
    if fired_index != shot_index:
        if t < shot['at']:
            continue
        ball.setVelocity(shot['velocity'])
        fired_index = shot_index
        print('[CLEAN SHOT %d/2] %s launched vx=%+.2f vy=%+.2f; keeper NOT repositioned' %
              (shot_index + 1, shot['name'], shot['velocity'][0], shot['velocity'][1]), flush=True)

    bp = ball.getPosition()
    bv = ball.getVelocity()
    kp = keeper.getPosition()
    dist = ((bp[0]-kp[0])**2 + (bp[1]-kp[1])**2)**0.5
    if not blocked and dist < .30 and bv[0] < -.12:
        blocked = True
        print('[CLEAN SHOT %d PHYSICAL DEFLECTION] t=%.2f ball-vx=%+.2f distance=%.2f' %
              (shot_index + 1, t, bv[0], dist), flush=True)
    if previous_x is not None and previous_x < GOAL_LINE_X <= bp[0] and not finished:
        finished = True
        print('[CLEAN SHOT %d GOAL LINE] t=%.2f crossed x=4.50 y=%+.3f keeper_y=%+.3f' %
              (shot_index + 1, t, bp[1], kp[1]), flush=True)
    previous_x = bp[0]
    if t - LAST_PRINT >= 0.40:
        LAST_PRINT = t
        print('[CLEAN SHOT %d TELEMETRY] t=%.2f ball=(%+.3f,%+.3f) vx=%+.2f keeper_y=%+.3f separation=%.3f' %
              (shot_index + 1, t, bp[0], bp[1], bv[0], kp[1], dist), flush=True)
    # After each run, transition to the next shot's pre-launch waiting period.
    if shot_index + 1 < len(SHOTS) and t >= SHOTS[shot_index + 1]['at'] - RESET_LEAD:
        shot_index += 1
