"""Host-side 1:14 Jiusi PT14R IRL narrow-hallway simulator suite (no Docker required)."""
import ctypes as C
import math
from pathlib import Path
import random
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SO_PATH = "/tmp/irl_controller.so"


def build_and_load():
    subprocess.run(["bash", str(ROOT / "sim/build_controller.sh"), SO_PATH], check=True)
    lib = C.CDLL(SO_PATH)
    lib.actuator_period_ms.restype = C.c_uint
    lib.reset_controller.restype = None
    lib.submit_scan.argtypes = [C.POINTER(C.c_float), C.c_uint32, C.c_uint32]
    lib.actuate.argtypes = [
        C.c_uint32, C.c_bool, C.POINTER(C.c_double), C.POINTER(C.c_bool), C.POINTER(C.c_int)
    ]
    lib.actuate.restype = C.c_char_p
    lib.speed_scale.restype = C.c_double
    return lib


def ray_seg_dist(ox, oy, dx, dy, x1, y1, x2, y2):
    vx, vy = x2 - x1, y2 - y1
    denom = dx * vy - dy * vx
    if abs(denom) < 1e-12:
        return None
    wx, wy = x1 - ox, y1 - oy
    t = (wx * vy - wy * vx) / denom
    u = (wx * dy - wy * dx) / denom
    if t >= 0.0 and 0.0 <= u <= 1.0:
        return t
    return None


def cast_scan(x, y, yaw, walls, noise_std=0.02, pitch_stretch=1.02, drop_bins=()):
    bins = (C.c_float * 360)()
    for b in range(360):
        # Clockwise scan angle relative to heading (0 = forward, 90 = right, 270 = left)
        ang = yaw - math.radians(b)
        dx, dy = math.cos(ang), math.sin(ang)
        best = 12.0
        for x1, y1, x2, y2 in walls:
            d = ray_seg_dist(x, y, dx, dy, x1, y1, x2, y2)
            if d is not None and d < best:
                best = d
        if b in drop_bins:
            best = 12.0
        elif best < 11.9:
            best = max(0.05, best * pitch_stretch + random.gauss(0.0, noise_std))
        bins[b] = best
    return bins


def seg_intersects(ax, ay, bx, by, cx, cy, dx, dy):
    def ccw(px, py, qx, qy, rx, ry):
        return (ry - py) * (qx - px) > (qy - py) * (rx - px)
    return (ccw(ax, ay, cx, cy, dx, dy) != ccw(bx, by, cx, cy, dx, dy) and
            ccw(ax, ay, bx, by, cx, cy) != ccw(ax, ay, bx, by, dx, dy))


def pt14r_collides(x, y, yaw, walls):
    # Physical 0.32 x 0.23 m Jiusi PT14R footprint
    hl, hw = 0.16, 0.115
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(x + lx * c - ly * s, y + lx * s + ly * c)
               for lx, ly in [(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)]]
    for i in range(4):
        ax, ay = corners[i]
        bx, by = corners[(i + 1) % 4]
        for x1, y1, x2, y2 in walls:
            if seg_intersects(ax, ay, bx, by, x1, y1, x2, y2):
                return True
    return False


def load_track(path):
    lines = [line.partition("#")[0].split() for line in Path(path).read_text().splitlines()]
    geom = [list(map(float, l)) for l in lines if l]
    return geom[0][:3], geom[1:]


def make_loop(width):
    outer = [(-0.5, -0.5, 6.5, -0.5), (6.5, -0.5, 6.5, 5.5),
             (6.5, 5.5, -0.5, 5.5), (-0.5, 5.5, -0.5, -0.5)]
    inner = [(-0.5 + width, -0.5 + width, 6.5 - width, -0.5 + width),
             (6.5 - width, -0.5 + width, 6.5 - width, 5.5 - width),
             (6.5 - width, 5.5 - width, -0.5 + width, 5.5 - width),
             (-0.5 + width, 5.5 - width, -0.5 + width, -0.5 + width)]
    obs_y = -0.5 + 0.25 * width
    obs = [(3.8, obs_y, 3.94, obs_y), (3.94, obs_y, 3.94, obs_y + 0.14),
           (3.94, obs_y + 0.14, 3.8, obs_y + 0.14), (3.8, obs_y + 0.14, 3.8, obs_y)]
    return [0.5, -0.5 + 0.35 * width, -0.10], outer + inner + obs


def run_case(lib, name, pose, walls, duration_s=30.0, speed=1.5, grip=0.65, trim=0.03,
             coast_tau=0.35, scan_ms=105, expect_stop=False):
    random.seed(42)
    lib.reset_controller()
    x, y, yaw = pose
    delta, v, dt = 0.0, 0.0, 0.01
    last_s, last_c = -scan_ms, -20
    td, tv = 0.0, 0.0
    steer_val, status = 0.0, ""
    for step in range(int((duration_s + 3.5) / dt)):
        t_ms = step * 10
        if t_ms - last_s >= scan_ms:
            last_s = t_ms
            drop = (72, 73, 74) if ((step // 10) % 3 == 0) else ()
            bins = cast_scan(x, y, yaw, walls, drop_bins=drop)
            lib.submit_scan(bins, t_ms, scan_ms)
        if t_ms - last_c >= 20:
            last_c = t_ms
            s, d, th = C.c_double(), C.c_bool(), C.c_int()
            status = lib.actuate(t_ms, False, C.byref(s), C.byref(d), C.byref(th)).decode()
            steer_val = s.value
            td = 0.45 * s.value * grip + trim
            tv = (speed * lib.speed_scale()) if d.value else 0.0
            if not expect_stop and t_ms > 3500 and not d.value and v < 0.05:
                print(f"[{name}] FAIL STOPPED t={t_ms/1000:.2f}s ({x:.2f},{y:.2f}) "
                      f"yaw={math.degrees(yaw):.0f} steer={steer_val:.2f}")
                return False
        delta += max(-3.0 * dt, min(3.0 * dt, td - delta))
        v += (tv - v) * min(1.0, dt / coast_tau)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += (v / 0.21) * math.tan(delta) * dt
        if pt14r_collides(x, y, yaw, walls):
            print(f"[{name}] FAIL COLLISION t={t_ms/1000:.2f}s ({x:.2f},{y:.2f}) "
                  f"yaw={math.degrees(yaw):.0f} v={v:.2f} steer={steer_val:.2f} {status}")
            return False
    if expect_stop and v > 0.05:
        print(f"[{name}] FAIL DID_NOT_STOP v={v:.2f} ({x:.2f},{y:.2f})")
        return False
    print(f"[{name}] OK end=({x:.2f},{y:.2f}) status={status}")
    return True


def main():
    lib = build_and_load()
    ok = True
    for w in (0.95, 1.05, 1.15):
        pose, walls = make_loop(w)
        ok &= run_case(lib, f"irl_{w:.2f}m_loop_sag", pose, walls, duration_s=30.0)

    n_pose, n_walls = load_track(ROOT / "sim/tracks/narrow_hallway.track")
    ok &= run_case(lib, "narrow_hallway_track_sag", n_pose, n_walls, duration_s=35.0)

    pinch_walls = [
        (-1.0, 0.50, 3.0, 0.50), (3.0, 0.50, 3.0, 1.40), (3.0, 1.40, 3.85, 1.40),
        (3.85, 1.40, 3.85, 0.50), (3.85, 0.50, 14.0, 0.50),
        (-1.0, -0.50, 14.0, -0.50), (-1.0, -0.50, -1.0, 0.50), (14.0, -0.50, 14.0, 0.50),
        (7.5, 0.04, 7.66, 0.04), (7.66, 0.04, 7.66, 0.20),
        (7.66, 0.20, 7.5, 0.20), (7.5, 0.20, 7.5, 0.04),
    ]
    ok &= run_case(lib, "1.0m_pinched_door_obs_sag", [0.0, -0.15, -0.12], pinch_walls, duration_s=8.0)
    ok &= run_case(lib, "1.0m_steep_16deg_wall_sag", [0.0, -0.15, -0.28], pinch_walls[:8], duration_s=6.5)

    dead_end = [(-1.0, 0.50, 8.0, 0.50), (-1.0, -0.50, 8.0, -0.50),
                (-1.0, -0.50, -1.0, 0.50), (8.0, -0.50, 8.0, 0.50)]
    ok &= run_case(lib, "1.0m_dead_end_stop_sag", [0.0, 0.0, 0.0], dead_end,
                   duration_s=8.0, expect_stop=True)

    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
