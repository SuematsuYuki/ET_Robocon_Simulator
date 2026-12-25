"""Exercise the normal Webots project entry point and check physical motion."""

import csv
import itertools
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def verify_viewpoint(world):
    viewpoint = re.search(r"^Viewpoint\s*\{([^}]*)\}", world.read_text(), re.MULTILINE)
    require(viewpoint is not None, "missing practice course viewpoint")
    fields = {}
    for key in ("position", "orientation"):
        field = re.search(rf"^\s*{key}[ \t]+([^\n]+)", viewpoint[1], re.MULTILINE)
        require(field is not None, f"missing viewpoint {key}")
        fields[key] = tuple(map(float, field[1].split()))

    # Rotate Webots' local +X viewing direction using the saved axis-angle rotation.
    x, y, z, angle = fields["orientation"]
    norm = math.hypot(x, y, z)
    x, y, z = x / norm, y / norm, z / norm
    cosine, sine = math.cos(angle), math.sin(angle)
    direction = (cosine + x * x * (1 - cosine), z * sine + x * y * (1 - cosine),
                 -y * sine + x * z * (1 - cosine))
    # The practice mat is centered at the world origin.
    camera = fields["position"]
    alignment = -sum(a * b for a, b in zip(direction, camera)) / math.hypot(*camera)
    require(alignment > math.cos(math.radians(10)), "the initial camera points away from the practice mat")


def run(webots, world, log):
    result = subprocess.run(
        [webots, "--batch", "--mode=fast", "--no-rendering", "--minimize",
         "--stdout", "--stderr", world],
        env={**os.environ, "ET_SIM_QUIT": "1", "ET_SIM_LOG": str(log)},
        capture_output=True, text=True, timeout=50, check=False,
    )
    output = result.stdout + result.stderr
    require(result.returncode == 0 and "ERROR:" not in output and "error:" not in output,
            output)
    require(log.is_file() and "Basic drive complete." in output, output)
    return log.read_bytes()


def verify_log(log, competition):
    with log.open(newline="", encoding="ascii") as stream:
        rows = [{key: value if key == "phase" else float(value) for key, value in row.items()}
                for row in csv.DictReader(stream)]
    phases = {key: list(group) for key, group in itertools.groupby(rows, lambda row: row["phase"])}
    require([key for key, _ in itertools.groupby(rows, lambda row: row["phase"])] == [
        "settle", "forward", "brake_forward", "reverse", "brake_reverse", "turn", "brake_turn", "complete"
    ], "missing or misordered phases")
    require(all(math.isfinite(value) for row in rows for value in row.values()
                if isinstance(value, float)), "non-finite sample")
    require(all(0 <= row["ground_brightness_pct"] <= 100 and 0 <= row["front_distance_m"] <= 2
                for row in rows), "invalid color or distance measurements")
    require(max(row["hub_gyro_z_rad_s"] for row in phases["turn"]) > 0.5, "gyro did not detect turning")
    require(all(abs(row["arm_encoder_rad"]) < 0.03 for row in rows), "arm did not hold its initial position")
    require(all(abs(b["time_s"] - a["time_s"] - 0.008) < 1e-8 for a, b in zip(rows, rows[1:])),
            "invalid simulation time increment")
    require(all(abs(row["true_z_m"]) < 0.015 for row in rows), "chassis fell or lifted")

    settled = phases["settle"][-1]
    # SPIKE-RT reports integer degrees while the CSV and odometry use radians.
    for row in rows:
        for key in ("left_encoder_rad", "right_encoder_rad", "left_speed_rad_s", "right_speed_rad_s"):
            degrees = math.degrees(row[key])
            require(abs(degrees - round(degrees)) < 1e-6, f"non-integer SPIKE-RT value for {key}")
        require(row["line_brightness_pct"].is_integer(), "SPIKE-RT reflection must be an integer percent")
    gravity = math.hypot(*(settled[f"hub_accel_{axis}_m_s2"] for axis in "xyz"))
    require(9.5 < gravity < 10.1, f"unexpected stationary acceleration {gravity:.3f} m/s²")
    forward = phases["brake_forward"][-1]
    reverse = phases["brake_reverse"][-1]
    turned = phases["complete"][-1]
    if competition:
        require(settled["true_x_m"] < 0 and settled["true_y_m"] > 0,
                "vehicle is not in the L start area")
        require(settled["ground_brightness_pct"] < 30 and forward["ground_brightness_pct"] < 30
                and turned["ground_brightness_pct"] > 55,
                "color sensor did not see the black start line and white lane")
    else:
        require(settled["ground_brightness_pct"] > 40, "color sensor does not see the white mat")
    require(math.hypot(settled["true_x_m"] - rows[0]["true_x_m"],
                       settled["true_y_m"] - rows[0]["true_y_m"]) < 0.012,
            "robot drifted during settle")
    heading = settled["true_yaw_rad"]
    cos_heading = math.cos(heading)
    sin_heading = math.sin(heading)

    def projected_travel(start, end):
        dx = end["true_x_m"] - start["true_x_m"]
        dy = end["true_y_m"] - start["true_y_m"]
        return dx * cos_heading + dy * sin_heading, -dx * sin_heading + dy * cos_heading

    forward_m, forward_drift = projected_travel(settled, forward)
    reverse_m, reverse_drift = projected_travel(forward, reverse)
    turn_rad = math.remainder(turned["true_yaw_rad"] - reverse["true_yaw_rad"], 2 * math.pi)
    require(abs(forward_m - 0.40) < 0.025, f"forward distance {forward_m:.4f} m")
    require(abs(reverse_m + 0.22) < 0.025, f"reverse distance {reverse_m:.4f} m")
    require(max(abs(forward_drift), abs(reverse_drift)) < 0.025, "straight lateral drift")
    require(abs(turn_rad - math.pi / 2) < math.radians(13), f"turn {math.degrees(turn_rad):.2f} degrees")
    require(math.hypot(turned["true_x_m"] - reverse["true_x_m"],
                       turned["true_y_m"] - reverse["true_y_m"]) < 0.03,
            "turn translated the chassis")
    require(abs(forward["odom_x_m"] - settled["odom_x_m"] - 0.40) < 0.005, "forward odometry")
    require(abs(reverse["odom_x_m"] - forward["odom_x_m"] + 0.22) < 0.005, "reverse odometry")
    require(abs(turned["odom_yaw_rad"] - reverse["odom_yaw_rad"] - math.pi / 2) < 0.025,
            "turn odometry")
    for phase in ("brake_forward", "brake_reverse", "brake_turn"):
        end = phases[phase][-1]
        require(max(abs(end["left_speed_rad_s"]), abs(end["right_speed_rad_s"])) < 0.05,
                f"wheel did not stop in {phase}")
    print(f"Forward {forward_m:.4f} m, reverse {reverse_m:.4f} m, turn {math.degrees(turn_rad):.2f} deg")


if __name__ == "__main__":
    webots, world, *flags = sys.argv[1:]
    verify_viewpoint(Path(world))
    with tempfile.TemporaryDirectory(prefix="et-webots-") as directory:
        log = Path(directory) / "drive.csv"
        first = run(webots, world, log)
        verify_log(log, "--competition" in flags)
        log.unlink()
        second = run(webots, world, log)
        require(first == second, "repeat run changed with the same world, seed and executable")
