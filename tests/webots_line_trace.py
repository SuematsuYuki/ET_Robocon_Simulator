"""Check both 2026 start lanes through the first blue mark."""

import csv
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def verify_csv(path, right, specifications):
    with path.open(newline="", encoding="ascii") as stream:
        rows = list(csv.DictReader(stream))
    assert rows and rows[0]["phase"] == "trace_settle"
    assert any(row["phase"] == "trace_seek" for row in rows)
    tracing = [row for row in rows if row["phase"] == "line_trace"]
    assert tracing, "robot did not acquire the line"
    assert rows[-1]["phase"] == "trace_blue_stop", "robot did not finish at the blue marker"

    # Check ordered locations in the hairpin and outer curve using the Supervisor log.
    # Truth is only used here, not in the steering controller.
    side = 1 if right else -1
    journey = iter((side * float(row["true_x_m"]), float(row["true_y_m"])) for row in tracing)
    for name, x, y in (("inner bend", 0.6, 0.96), ("hairpin", 1.6, 1.9),
                       ("outer curve", 2.45, 0.75)):
        assert any(math.hypot(px - x, py - y) < 0.23 for px, py in journey), name

    blue = [row for row in rows if row["phase"] == "trace_blue_stop"]
    assert any(float(row["ground_b"]) - float(row["ground_r"]) > 25 for row in blue)
    stop = rows[-1]
    assert 2.8 < side * float(stop["true_x_m"]) < 3.0 and -0.16 < float(stop["true_y_m"]) < 0.28
    assert max(abs(float(stop[field])) for field in ("left_speed_rad_s", "right_speed_rad_s")) < 0.05
    elapsed = float(stop["time_s"])
    assert 15 < elapsed < 60
    if specifications:
        first = rows[0]
        assert math.isclose(float(first["time_s"]), 0.010, abs_tol=1e-8)
        for index, row in enumerate(rows):
            time = float(row["time_s"])
            peripheral = float(row["peripheral_sample_time_s"])
            imu = float(row["imu_sample_time_s"])
            assert math.isclose(time, 0.010 + index * 0.008, abs_tol=1e-8), "control period"
            assert math.isclose(peripheral * 100, round(peripheral * 100), abs_tol=1e-6), "100 Hz peripherals"
            assert 0 <= time - peripheral < 0.010 and math.isclose(imu, time, abs_tol=1e-8)
            before = rows[max(0, index - 1)]
            if row["peripheral_sample_time_s"] == before["peripheral_sample_time_s"]:
                for key in ("line_brightness_pct", "front_distance_m", "side_force_n", "left_encoder_rad"):
                    assert row[key] == before[key], f"{key} changed before next acquisition"
            force = float(row["side_force_n"])
            assert force == 0 or 2.5 <= force <= 10.0
            assert 0.05 <= float(row["front_distance_m"]) <= 2.0
    profile = "spec" if specifications else "ideal"
    print(f"{profile} {'R' if right else 'L'}: blue marker reached and wheels stopped at {elapsed:.2f} s")


if __name__ == "__main__":
    launcher, webots, *flags = sys.argv[1:]
    specifications = "--spec" in flags
    with tempfile.TemporaryDirectory(prefix="et-line-trace-") as directory:
        for right in (False, True):
            log = Path(directory) / ("right.csv" if right else "left.csv")
            result = subprocess.run(
                ["bash", launcher, "--line-trace", "--right" if right else "--left",
                 "--sensor-profile=spec" if specifications else "--sensor-profile=ideal",
                 "--batch", "--mode=fast", "--no-rendering", "--minimize", "--stdout", "--stderr"],
                env={**os.environ, "ET_SIM_WEBOTS": webots, "ET_SIM_QUIT": "1", "ET_SIM_LOG": str(log)},
                capture_output=True, text=True, timeout=95, check=False,
            )
            output = result.stdout + result.stderr
            assert result.returncode == 0 and "ERROR:" not in output, output
            console = [line for line in output.splitlines() if "[line trace]" in line]
            assert len(console) > 4 and "trace_blue_stop" in console[-1], output
            assert all("brightness=" in line and "L/R cmd=" in line and "measured=" in line
                       for line in console)
            verify_csv(log, right, specifications)
