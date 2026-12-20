#!/usr/bin/env python3
"""Standalone camera-based RED 0 goalkeeper, independent of previous project keeper code.

World-axis lateral movement is produced ONLY by the NAO's leg motors via Webots
Motion files; GPS is used for closed-loop feedback. No supervisor access or body
teleportation. Do not infer distance from the motion filename: GPS is definitive.
"""
import math
from pathlib import Path

from controller import Robot, Motion
from ball_geometry import body_rotation
from vision import Vision

DT_MS = 20                         # WorldInfo.basicTimeStep
TARGET_LIMIT = 1.0                 # goalkeeper must remain near mouth of goal
GOALIE_X = 4.18  # 23 cm closer to the goal line (x=4.50)
Y_DEADBAND = 0.065                 # 6.5 cm: maintain coverage once reached
CAMERA_HOLD_SECONDS = 6.0          # do not cancel during a brief camera occlusion
MAX_RUN_SECONDS = 38.0             # test boundary; not a timeout per step
Y_LIMIT = 1.15                     # goalkeeper-only operating boundary
MIN_GOALIE_HEIGHT = 0.16           # stop on a real fall
MOTION_START_DELAY = 0.85          # let knees settle to initial crouch
PRINT_PERIOD = 0.40
VISION_PERIOD = 0.12
# Only move the head when a real ball is detected (no scanning oscillation).
# CameraTop can look far ahead; CameraBottom is pitched down for near shots.
HEAD_DEFAULT_PITCH = 0.36
HEAD_PITCH_MIN = -0.12
HEAD_PITCH_MAX = 0.49  # NaoV6.proto hard joint limit: 0.514872
HEAD_YAW_MAX = 0.95
HEAD_TRACK_GAIN = 0.65
HEAD_RECENT_SECONDS = 0.70
HEAD_RECENTER_DELAY = 1.80
# Conservative save-and-recover test parameters. The camera, not the launcher,
# determines when a shot is approaching; the existing sidestep gait is unchanged.
# Upper camera tracks the shot; only a freshly visible, nearby ball in the
# LOWER camera may initiate the blocking kneel.
LOWER_SAVE_MAX_DISTANCE = 0.90  # metres ahead of the goalkeeper, measured by camera
LOWER_SAVE_REAR_MARGIN = 0.10   # allow small projection error at the feet
SAVE_LATERAL_TOLERANCE = 0.45    # don't interrupt a sidestep too early
SAVE_HOLD_SECONDS = 3.00
SAVE_RECOVER_SECONDS = 1.60
SAVE_COOLDOWN_SECONDS = 2.50

SPEED_MODE = "wide_original_gait"  # name identifies generated original-derived motions

LEG_NAMES = (
    'LHipYawPitch', 'LHipRoll', 'LHipPitch', 'LKneePitch', 'LAnklePitch', 'LAnkleRoll',
    'RHipYawPitch', 'RHipRoll', 'RHipPitch', 'RKneePitch', 'RAnklePitch', 'RAnkleRoll',
)
# Gait's first frame, matching the real motions. Avoid old strict pose-readiness
# gate which could hang forever when a leg motor did not quite reach a threshold.
CROUCH = dict(zip(LEG_NAMES,
    (0.0, 0.019, -0.523, 1.047, -0.523, -0.019,
     0.0, 0.019, -0.523, 1.047, -0.523, -0.019)))


# Spider-style forward smother save: compared with the previous wide squat,
# the ankles are pitched less than the hips so the torso leans farther forward,
# making the hands reach out toward the ball rather than staying beside the body.
# It remains a two-feet-planted posture to preserve balance and stand-up recovery.
SAVE_CROUCH = dict(zip(LEG_NAMES,
    # Pitch balance changed so the torso tilts TOWARD the ball instead of
    # reclining. Low, two-feet-planted reach; avoid exceeding NAO joint limits.
    (0.0, 0.022, -1.36, 2.08, -1.02, -0.028,
     0.0, 0.022, -1.36, 2.08, -1.02, -0.028)))

# Keep the original raised guard while tracking. During the save, move the arms
# forward and outward, approximating a smother/block with both hands reaching
# towards the incoming ball.
ARM_READY = {
    'LShoulderPitch': 0.70, 'RShoulderPitch': 0.70,
    'LShoulderRoll': 0.38, 'RShoulderRoll': -0.38,
    'LElbowYaw': -0.25, 'RElbowYaw': 0.25,
    'LElbowRoll': -0.60, 'RElbowRoll': 0.60,
}
ARM_BLOCK = {
    # NAO pitch 0 aims the upper arm forward; positive pitch rotates
    # it downward. Aim forward/down with slight outward spread, not overhead.
    'LShoulderPitch': 0.92, 'RShoulderPitch': 0.92,
    'LShoulderRoll': 0.32, 'RShoulderRoll': -0.32,
    'LElbowYaw': -0.10, 'RElbowYaw': 0.10,
    'LElbowRoll': -0.18, 'RElbowRoll': 0.18,
}


def clamp(value, low, high):
    return min(high, max(low, value))


def predicted_y(observations, keeper_x=GOALIE_X):
    """Camera-only, forward-extrapolated ball y, or a pre-shot heuristic.

    Before launch, use the ball side to occupy part of that half of the goal.
    No knowledge of shot launcher velocity or ground-truth BALL position is used.
    After two or more frames reveal motion toward goal, estimate interception
    at keeper x. Regression avoids differentiating adjacent noisy pixels.
    """
    if not observations:
        return None
    t, x, y = observations[-1]
    pre = clamp(0.34*y, -0.45, 0.45)
    if len(observations) < 3:
        return pre
    # 0.7s least-squares regression: velocity from actual camera positions.
    recent = [(a, b, c) for a, b, c in observations if t-a <= 0.75]
    if len(recent) < 3:
        return pre
    mt = sum(a for a, _, _ in recent)/len(recent)
    denom = sum((a-mt)**2 for a, _, _ in recent)
    if denom < 0.015:
        return pre
    vx = sum((a-mt)*b for a, b, _ in recent)/denom
    vy = sum((a-mt)*c for a, _, c in recent)/denom
    if vx < 0.26:
        return pre
    eta = clamp((keeper_x-x)/vx, 0.0, 3.0)
    return clamp(y+vy*eta, -TARGET_LIMIT, TARGET_LIMIT)


class Keeper:
    def __init__(self):
        self.robot = Robot()
        self.dt = int(self.robot.getBasicTimeStep())
        self.gps = self.robot.getDevice('gps')
        self.gps.enable(self.dt)
        self.imu = self.robot.getDevice('inertial unit')
        self.imu.enable(self.dt)
        self.camera = self.robot.getDevice('CameraTop')
        self.vision = Vision(self.camera, stride=2, min_px=3)
        self.vision.enable(self.dt)
        # NAO lower camera looks roughly 40 degrees farther downward.
        # It continues finding the ball when the upper camera loses a close shot.
        self.camera_bottom = self.robot.getDevice('CameraBottom')
        self.vision_bottom = Vision(self.camera_bottom, stride=2, min_px=3)
        self.vision_bottom.enable(self.dt)
        self.head_yaw = self.robot.getDevice('HeadYaw')
        self.head_pitch = self.robot.getDevice('HeadPitch')
        self.head_yaw_sensor = self.robot.getDevice('HeadYawS')
        self.head_pitch_sensor = self.robot.getDevice('HeadPitchS')
        self.head_yaw_sensor.enable(self.dt)
        self.head_pitch_sensor.enable(self.dt)
        self.head_yaw.setVelocity(0.85)
        self.head_pitch.setVelocity(0.60)
        # Start looking at the nearby pitch, not straight toward the far goal.
        self.head_target_yaw = 0.0
        self.head_target_pitch = HEAD_DEFAULT_PITCH
        self.head_last_track = -1e9
        self.head_yaw.setPosition(self.head_target_yaw)
        self.head_pitch.setPosition(self.head_target_pitch)
        self.motors = {name:self.robot.getDevice(name) for name in LEG_NAMES}
        # Keep the arms in a compact, slightly raised goalkeeper guard.
        # The sidestep Motion files animate only the legs, so these arm
        # commands hold independently without altering the proven gait.
        # Left/right signs are mirrored to keep the stance symmetric.
        self.arm_motors = {name: self.robot.getDevice(name) for name in ARM_READY}
        for name, motor in self.arm_motors.items():
            motor.setVelocity(1.8)
            motor.setPosition(ARM_READY[name])
        print('[CLEAN KEEPER ARMS] ready guard; open wide on incoming save', flush=True)
        self.motions = {}
        here = Path(__file__).resolve().parent
        for direction in ('Left','Right'):
            path = here / ('SideStep%sContinuous.motion' % direction)
            if not path.is_file():
                raise FileNotFoundError('CLEAN KEEPER motion file missing: %s' % path)
            motion = Motion(str(path))
            motion.setLoop(True)
            self.motions[direction] = motion
            print('[CLEAN KEEPER LOADED] %s %.3fs' % (path.name, motion.getDuration()/1000.),flush=True)
        self.motion = None
        self.motion_name = None
        self.motion_start = None
        self.target_y = None
        self.last_target_at = -1e9
        self.observations = []
        self.last_vision = -1e9
        self.last_print = -1e9
        self.start_y = None
        self.last_cycle = -1
        self.last_progress_check = None
        self.fallen = False
        self.save_state = 'TRACK'
        self.save_state_since = -1e9
        self.save_cooldown_until = 0.0
        self.last_ball_seen = -1e9
        self.last_ball_xy = None
        self.last_bottom_seen = -1e9
        self.last_bottom_xy = None
        print('[CLEAN KEEPER] independent camera+GPS control; no old safety/prep/loop controller',flush=True)

    def stop(self, why, now):
        if self.motion is None:
            return
        self.motion.stop()
        self.motion = None
        self.motion_name = None
        self.motion_start = None
        print('[CLEAN KEEPER STOP] t=%.2f cause=%s' % (now,why),flush=True)

    def observe(self, now, pos):
        if now-self.last_vision < VISION_PERIOD:
            return
        self.last_vision = now
        try:
            rotation = body_rotation(self.imu.getQuaternion())
        except Exception as exc:
            print('[CLEAN KEEPER CAMERA ERROR] imu=%s'%exc,flush=True)
            return
        if rotation is None:
            return
        yaw = self.head_yaw_sensor.getValue()
        pitch = self.head_pitch_sensor.getValue()
        # Always check BOTH cameras. Earlier code broke out after a top-camera
        # detection, accidentally preventing the lower camera from triggering a save.
        sightings = {}
        for label, vision in (('top', self.vision), ('bottom', self.vision_bottom)):
            vision.set_pose(pos, rotation, yaw, pitch)
            vision.set_head_pitch(-pitch)
            candidate = vision.best_ball(vision.grab())
            if candidate is None or candidate.world_xy is None:
                continue
            cx, cy = candidate.world_xy
            if not (math.isfinite(cx) and math.isfinite(cy)):
                continue
            if not (-4.6 < cx < 4.6 and abs(cy) < 3.5):
                continue
            sightings[label] = candidate
        if 'bottom' in sightings:
            self.last_bottom_seen = now
            self.last_bottom_xy = sightings['bottom'].world_xy
        # Prefer upper camera for far-field tracking, lower camera otherwise.
        source = 'top' if 'top' in sightings else 'bottom'
        best = sightings.get(source)
        if best is None:
            self.update_head(now, None, None)
            return
        bx, by = best.world_xy
        if not (math.isfinite(bx) and math.isfinite(by)) or not (-4.6 < bx < 4.6 and abs(by) < 3.5):
            self.update_head(now, None, None)
            return
        self.update_head(now, best, source)
        # Camera-only observations; the launcher neither transmits nor sets targets.
        # The sight direction is computed from this observed position and the
        # robot pose; no privileged ground-truth ball coordinates are used.
        self.last_ball_seen = now
        self.last_ball_xy = (bx, by)
        self.observations.append((now,bx,by))
        self.observations = self.observations[-14:]
        candidate = predicted_y(self.observations, keeper_x=pos[0])
        if candidate is not None:
            # Keep the target during a camera gap rather than re-entering prepare.
            self.target_y = clamp(candidate,-TARGET_LIMIT,TARGET_LIMIT)
            self.last_target_at = now
            print('[CLEAN KEEPER CAMERA] t=%.2f ball=(%.3f,%.3f) target_y=%+.3f' %
                  (now,bx,by,self.target_y),flush=True)

    def update_head(self, now, ball, camera_source):
        """Look towards an actually observed ball; never sweep blindly.

        Angle errors come from each camera's pixel centre. CameraBottom's
        intrinsic downward tilt is already included in the image geometry;
        each camera is centred by correcting its own image-space elevation.
        """
        if ball is not None:
            self.head_last_track = now
            # bearing is positive to the left; elevation positive upward.
            bearing = clamp(ball.bearing, -0.40, 0.40)
            elevation = clamp(ball.elevation, -0.38, 0.38)
            current_yaw = self.head_yaw_sensor.getValue()
            current_pitch = self.head_pitch_sensor.getValue()
            desired_yaw = current_yaw + HEAD_TRACK_GAIN*bearing
            desired_pitch = current_pitch - HEAD_TRACK_GAIN*elevation
            self.head_target_yaw = clamp(desired_yaw, -HEAD_YAW_MAX, HEAD_YAW_MAX)
            self.head_target_pitch = clamp(desired_pitch, HEAD_PITCH_MIN, HEAD_PITCH_MAX)
            self.head_yaw.setPosition(self.head_target_yaw)
            self.head_pitch.setPosition(self.head_target_pitch)
            if now-self.last_print < VISION_PERIOD+0.05:
                print('[CLEAN KEEPER HEAD] %s yaw=%+.2f pitch=%+.2f' %
                      (camera_source, self.head_target_yaw, self.head_target_pitch), flush=True)
            return
        # When ball drops out of view, do NOT start an old left/right sweep.
        # Hold its last direction briefly, then face the likely shooting area
        # while looking down enough to see the pitch in front of the keeper.
        if now-self.head_last_track > HEAD_RECENTER_DELAY:
            self.head_target_yaw = 0.0
            self.head_target_pitch = HEAD_DEFAULT_PITCH
            self.head_yaw.setPosition(self.head_target_yaw)
            self.head_pitch.setPosition(self.head_target_pitch)

    def lower_camera_save_ready(self, now, pos):
        """Trigger ONLY when CameraBottom actually sees the ball near the feet.

        CameraTop is deliberately never allowed to start a save. The short
        freshness window prevents a previously seen ball from retriggering.
        """
        if now-self.last_bottom_seen > VISION_PERIOD + 0.06:
            return False
        if self.last_bottom_xy is None:
            return False
        bx, by = self.last_bottom_xy
        distance_ahead = pos[0]-bx  # RED goalkeeper faces toward decreasing X
        if not (-LOWER_SAVE_REAR_MARGIN <= distance_ahead <= LOWER_SAVE_MAX_DISTANCE):
            return False
        if abs(by-pos[1]) > SAVE_LATERAL_TOLERANCE:
            return False
        return True

    def set_leg_pose(self, pose):
        for name, motor in self.motors.items():
            motor.setPosition(pose[name])

    @staticmethod
    def smoothstep(value):
        u = clamp(value, 0.0, 1.0)
        return u*u*(3.0-2.0*u)

    def set_save_blend(self, amount):
        # Leg and arm transitions are synchronised; gait is always stopped first.
        amount = clamp(amount, 0.0, 1.0)
        for name, motor in self.motors.items():
            a = CROUCH[name]
            motor.setPosition(a + amount*(SAVE_CROUCH[name]-a))
        for name, motor in self.arm_motors.items():
            a = ARM_READY[name]
            motor.setPosition(a + amount*(ARM_BLOCK[name]-a))

    def save_and_recover(self, now, pos):
        """Return True while the kneel/block/rise animation owns both legs."""
        if self.save_state == 'TRACK':
            aligned = self.target_y is not None and abs(self.target_y-pos[1]) < SAVE_LATERAL_TOLERANCE
            if now >= self.save_cooldown_until and aligned and self.lower_camera_save_ready(now, pos):
                self.stop('lower_camera_close_ball_kneel',now)
                self.save_state = 'SAVE'
                self.save_state_since = now
                print('[CLEAN KEEPER SAVE] t=%.2f CameraBottom close ball -> forward smother squat + hands forward (hold %.2fs)' % (now, SAVE_HOLD_SECONDS), flush=True)
            else:
                return False
        elapsed = now-self.save_state_since
        if self.save_state == 'SAVE':
            # Lower rapidly with open arms; hold until the ball crosses the keeper.
            self.set_save_blend(self.smoothstep(elapsed/0.70))
            if elapsed >= SAVE_HOLD_SECONDS:
                self.save_state = 'RECOVER'
                self.save_state_since = now
                print('[CLEAN KEEPER RECOVER] t=%.2f rising after save attempt' % now, flush=True)
            return True
        if self.save_state == 'RECOVER':
            self.set_save_blend(1.0-self.smoothstep(elapsed/SAVE_RECOVER_SECONDS))
            if elapsed >= SAVE_RECOVER_SECONDS:
                self.save_state = 'TRACK'
                self.save_cooldown_until = now+SAVE_COOLDOWN_SECONDS
                self.observations = []
                print('[CLEAN KEEPER READY] t=%.2f rise complete; ready for next ball' % now, flush=True)
            return True
        return False

    def tick(self):
        now = self.robot.getTime()
        pos = self.gps.getValues()
        if not all(math.isfinite(v) for v in pos):
            return
        if self.start_y is None:
            self.start_y = pos[1]
        if pos[2] < MIN_GOALIE_HEIGHT and now > 1.0:
            if not self.fallen:
                self.fallen = True
                self.stop('fallen',now)
                print('[CLEAN KEEPER FALL] z=%.3f; stop, do not spoof a save' % pos[2],flush=True)
            return
        self.observe(now,pos)
        if now < MOTION_START_DELAY:
            for name, motor in self.motors.items():
                motor.setPosition(CROUCH[name])
            return
        if now > MAX_RUN_SECONDS:
            self.stop('test_end',now)
            return
        # CameraTop guides sidestepping. CameraBottom alone triggers the deep save;
        # no early kneeling based only on upper-camera ball velocity.
        # Crouch only after the sidestep reached the incoming ball's lane;
        # during recovery do not allow the looping gait to retake leg motors.
        if self.save_and_recover(now, pos):
            return
        if self.target_y is None or now-self.last_target_at > CAMERA_HOLD_SECONDS:
            # Only stop after a *long* period without a usable camera target.
            self.stop('camera_target_expired',now)
            return
        error = self.target_y-pos[1]
        if abs(pos[1]) >= Y_LIMIT and pos[1]*error > 0.0:
            self.stop('keeper_goal_bounds',now)
            return
        if abs(error) <= Y_DEADBAND:
            self.stop('intercept_position_reached',now)
        else:
            # Red goal faces world -X (heading pi). Robot LEFT => world -Y.
            direction = 'Left' if error < 0.0 else 'Right'
            if direction != self.motion_name:
                self.stop('direction_change',now)
                self.motion = self.motions[direction]
                self.motion_name = direction
                self.motion.setLoop(True)
                self.motion.play()
                self.motion_start = now
                self.last_cycle = 0
                self.last_progress_check = (now,pos[1])
                print('[CLEAN KEEPER START] t=%.2f dir=%s y=%+.3f target=%+.3f' %
                      (now,direction,pos[1],self.target_y),flush=True)
            elif self.motion.isOver():
                # This should not happen when setLoop(True), but never silently stop.
                self.motion.play()
                print('[CLEAN KEEPER RESTART] t=%.2f' % now,flush=True)
        if self.motion is not None:
            elapsed = now-self.motion_start
            dur = self.motion.getDuration()/1000.
            cycle = int(elapsed/dur) if dur>0 else 0
            if cycle>self.last_cycle:
                self.last_cycle = cycle
                print('[CLEAN KEEPER STEP CYCLE] t=%.2f cycle=%d y=%+.3f travel=%+.3f target=%+.3f' %
                      (now,cycle,pos[1],pos[1]-self.start_y,self.target_y),flush=True)
            if self.last_progress_check is not None and now-self.last_progress_check[0]>=2.0:
                dy=pos[1]-self.last_progress_check[1]
                print('[CLEAN KEEPER ACTUAL TRAVEL] t=%.2f 2s_delta_y=%+.3f total=%+.3f' %
                      (now,dy,pos[1]-self.start_y),flush=True)
                self.last_progress_check=(now,pos[1])
        if now-self.last_print>=PRINT_PERIOD:
            self.last_print=now
            print('[CLEAN KEEPER GPS] t=%.2f y=%+.3f target=%s motion=%s height=%.3f' %
                  (now,pos[1],('%.3f'%self.target_y) if self.target_y is not None else '-',
                   self.motion_name or 'none',pos[2]),flush=True)

    def run(self):
        while self.robot.step(self.dt) != -1:
            self.tick()


if __name__ == '__main__':
    Keeper().run()
