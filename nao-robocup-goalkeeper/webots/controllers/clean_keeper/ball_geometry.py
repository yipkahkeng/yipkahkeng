"""NAO camera rays and local ball control, independent of Webots runtime.

Extrinsics follow NaoV6.proto: head anchor z=0.1265 m, camera offsets and
fixed downward rotations. Coordinates: x forward, y left, z up.
"""
import math

CAMERAS = {"CameraTop": (0.05871, 0.06364, 0.020946),
           "CameraBottom": (0.05071, 0.01774, 0.692901)}


def fit_ball_outline(points, valid_circle, full_evidence=False):
    """Fit the full sphere edge while ignoring a touching straight field line.

    Deterministic three-point consensus tolerates white-line/shadow outliers.
    The caller validates radius against the known sphere and measured pose.
    Return (pixel_x, pixel_y, radius, inlier_fraction), or None.
    """
    if len(points) < 16:
        return None
    # Candidate proposals stay bounded. Explicit striker fitting retains all
    # measured edges for the unchanged physical-radius/10-bin acceptance;
    # sparse proposal sampling must not erase a real observed silhouette arc.
    measured_points=points
    points = points[::max(1, len(points)//160)]
    evidence=measured_points if full_evidence else points
    best, best_score = None, 0
    state, count = 73, len(points)
    for _ in range(800):
        indices = []
        for _ in range(3):
            state = (1664525*state+1013904223) & 0xffffffff
            indices.append(state % count)
        (ax, ay), (bx, by), (cx, cy) = (points[i] for i in indices)
        determinant = 2*(ax*(by-cy)+bx*(cy-ay)+cx*(ay-by))
        if abs(determinant) < 1e-6:
            continue
        aa, bb, cc = ax*ax+ay*ay, bx*bx+by*by, cx*cx+cy*cy
        x = (aa*(by-cy)+bb*(cy-ay)+cc*(ay-by))/determinant
        y = (aa*(cx-bx)+bb*(ax-cx)+cc*(bx-ax))/determinant
        radius = math.hypot(x-ax, y-ay)
        if radius < 3. or not valid_circle(x, y, radius):
            continue
        inliers = [(px, py) for px, py in evidence
                   if abs(math.hypot(px-x, py-y)-radius) <= 1.25]
        bins = {int((math.atan2(py-y, px-x)+math.pi)*12/(2*math.pi)) % 12
                for px, py in inliers}
        if len(bins) < 10 or len(inliers) < 16:
            continue
        score = len(inliers)
        if score > best_score:
            best_score = score
            best = (x, y, radius, len(inliers)/len(evidence))
    return best


def matvec(m, v):
    return tuple(sum(row[j] * v[j] for j in range(3)) for row in m)


def body_rotation(q):
    """Remove the IMU's Rx(pi/2) mounting rotation from its quaternion."""
    if q is None or len(q) != 4 or not all(math.isfinite(v) for v in q):
        return None
    n = math.sqrt(sum(v * v for v in q))
    if n < 1e-9:
        return None
    x, y, z, w = (v / n for v in q)
    sensor = ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
              (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
              (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))
    return tuple((r[0], -r[2], r[1]) for r in sensor)


def head_rotate(v, yaw, pitch):
    c, s = math.cos(pitch), math.sin(pitch)
    x, y, z = c*v[0] + s*v[2], v[1], -s*v[0] + c*v[2]
    c, s = math.cos(yaw), math.sin(yaw)
    return (c*x-s*y, s*x+c*y, z)


def camera_origin(position, rotation, yaw, pitch, camera):
    cx, cz, _ = CAMERAS[camera]
    offset = head_rotate((cx, 0.0, cz), yaw, pitch)
    shift = matvec(rotation, (offset[0], offset[1], offset[2]+.1265))
    return tuple(position[i]+shift[i] for i in range(3))


def project_ball(position, rotation, yaw, pitch, camera, pixel, width, height, f_px):
    """Intersect a ball-center image ray with z=ball_radius (world frame).

    Return (world_x, world_y, body_forward, body_left), or None if the
    ray/pose cannot support a ground-ball estimate. No simulator truth inputs.
    """
    if rotation is None or camera not in CAMERAS or f_px <= 0:
        return None
    if not all(math.isfinite(v) for v in (*position, yaw, pitch, *pixel)):
        return None
    _, _, tilt = CAMERAS[camera]
    origin = camera_origin(position, rotation, yaw, pitch, camera)
    ray = (1.0, (width/2.0-pixel[0])/f_px, (height/2.0-pixel[1])/f_px)
    direction = matvec(rotation, head_rotate(ray, yaw, pitch+tilt))
    if direction[2] >= -0.02 or origin[2] <= 0.07:
        return None
    t = (0.07-origin[2])/direction[2]
    wx, wy = origin[0]+t*direction[0], origin[1]+t*direction[1]
    dx, dy = wx-position[0], wy-position[1]
    heading = math.atan2(rotation[1][0], rotation[0][0])
    c, s = math.cos(heading), math.sin(heading)
    forward, left = c*dx+s*dy, -s*dx+c*dy
    if not (0.05 < math.hypot(dx, dy) < 12.0):
        return None
    return wx, wy, forward, left


def kick_ready(local, now, max_age=0.30):
    """SkillShoot/SkillPass contact region established by kickgeo scans."""
    if local is None:
        return False
    forward, left, observed_at = local
    return (0 <= now-observed_at <= max_age and 0.12 <= forward <= 0.23
            and abs(left) <= 0.09)


def kick_prepare_ready(local, now):
    """Prepare closer: settling from walking shifts the body back about 4 cm."""
    return kick_ready(local, now) and local[0] <= 0.17


def choose_kick_motion(requested, local):
    """Reference Shoot uses the left foot; its reflection covers the right."""
    if requested == 'Shoot' and local is not None and local[1] < -0.015:
        return 'ShootRight'
    return requested


def approach_path_clear(position, target, peers, margin=0.50):
    """A nearby robot outside the short approach segment need not cause retreat."""
    if target is None:
        return False
    dx, dy = target[0]-position[0], target[1]-position[1]
    length2 = dx*dx+dy*dy
    for x, y in peers:
        u = 0.0 if length2 < 1e-9 else max(0.0,min(1.0,
            ((x-position[0])*dx+(y-position[1])*dy)/length2))
        if math.hypot(x-position[0]-u*dx, y-position[1]-u*dy) < margin:
            return False
    return True
