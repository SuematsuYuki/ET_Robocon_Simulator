#!/usr/bin/env python3
"""Run repeatable Re-HackS line tracing trials from WSL/Linux."""

import argparse
from collections import Counter
import csv
from datetime import datetime, timezone
import hashlib
from html import escape
from itertools import product
import json
import math
import os
from pathlib import Path
import random
import shutil
import signal
import statistics
import subprocess
import tempfile
import time


ROOT = Path(__file__).resolve().parents[1]
PID_NAMES = ("kp", "ki", "kd")
INFRA_FAILURES = {"wall_timeout", "launch_error", "webots_exit", "controller_exit", "missing_report",
                  "invalid_report", "controller_error", "unexpected_status", "simulation_ended"}


def gain_values(text):
    try:
        values = tuple(dict.fromkeys(float(part) for part in text.split(",")))
    except ValueError as error:
        raise argparse.ArgumentTypeError("expected comma-separated PID gains") from error
    if not all(math.isfinite(n) and n >= 0 for n in values):
        raise argparse.ArgumentTypeError("PID gains must be finite and nonnegative")
    return values


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=10, help="scenarios per PID candidate")
    parser.add_argument("--validation-trials", type=int, help="fresh scenarios for the winner (default 5 for a grid)")
    parser.add_argument("--seed", type=int, default=2027)
    parser.add_argument("--side", choices=("L", "R", "both"), default="both")
    parser.add_argument("--profile", choices=("spec", "ideal"), default="spec")
    parser.add_argument("--nominal", action="store_true", help="run the nominal vehicle without perturbations")
    parser.add_argument("--battery-percent", type=float, default=100.0, help="fixed starting charge (0 to 100)")
    parser.add_argument("--sim-timeout", type=float, default=45.0, help="simulated seconds per trial")
    parser.add_argument("--wall-timeout", type=float, default=90.0, help="real seconds per Webots process")
    parser.add_argument("--webots", default=os.environ.get("ET_SIM_WEBOTS", "webots"))
    parser.add_argument("--controller", type=Path, default=ROOT / "controllers/basic_drive/basic_drive")
    parser.add_argument("--baseline-controller", type=Path, help="earlier ELF built with the trial protocol")
    parser.add_argument("--output", type=Path)
    for name in PID_NAMES:
        parser.add_argument(f"--{name}", type=gain_values, default=(None,), help="comma-separated grid values")
    args = parser.parse_args()
    if args.trials < 1 or (args.validation_trials is not None and args.validation_trials < 0):
        parser.error("--trials must be positive and --validation-trials nonnegative")
    if not all(math.isfinite(n) and n > 0 for n in (args.sim_timeout, args.wall_timeout)):
        parser.error("timeouts must be finite and positive")
    if not 0 <= args.battery_percent <= 100:
        parser.error("--battery-percent must be from 0 to 100")
    for binary in filter(None, (args.controller, args.baseline_controller)):
        if not binary.is_file() or not os.access(binary, os.X_OK):
            parser.error(f"controller executable not found: {binary}; build it first")
    executable = shutil.which(args.webots)
    if executable is None:
        parser.error("Webots executable not found; specify --webots")
    args.webots = str(Path(executable).absolute())
    return args


def scenarios(args, n_trials, seed, offset=0):
    rng = random.Random(seed)
    spread = 0.0 if args.nominal else 1.0
    result = []
    for index in range(offset, offset + n_trials):
        side = ("L", "R")[index % 2] if args.side == "both" else args.side
        result.append(dict(
            scenario=index + 1, side=side, seed=rng.randrange(1, 2**31), battery_percent=args.battery_percent,
            friction=0.85 + spread * rng.uniform(-0.15, 0.15),
            color_noise_pct=spread * rng.uniform(0.0, 2.0),
            left_torque=0.16 * (1.0 + spread * rng.uniform(-0.12, 0.12)),
            right_torque=0.16 * (1.0 + spread * rng.uniform(-0.12, 0.12)),
            left_speed=13.0 * (1.0 + spread * rng.uniform(-0.08, 0.08)),
            right_speed=13.0 * (1.0 + spread * rng.uniform(-0.08, 0.08)),
            start_forward=spread * rng.uniform(-0.010, 0.010),
            start_lateral=spread * rng.uniform(-0.006, 0.006),
            start_yaw=spread * rng.uniform(-0.05, 0.05),
        ))
    return result


def world_for(template, case, profile):
    spec = "TRUE" if profile == "spec" else "FALSE"
    fields = ("trialReporting TRUE " f"sensorSpecifications {spec} "
              f"batteryPercent {case['battery_percent']} "
              f"translation {case['start_forward']} {case['start_lateral']} 0.002 "
              f"rotation 0 0 1 {case['start_yaw']} "
              f"motorMaxTorque {case['left_torque']} {case['right_torque']} "
              f"motorMaxVelocity {case['left_speed']} {case['right_speed']}")
    replacements = {
        "randomSeed 2027": f"randomSeed {case['seed']}",
        "coulombFriction [ 0.85 ]": f"coulombFriction [ {case['friction']} ]",
        'startSide "L"': f'startSide "{case["side"]}"',
        "SpikeDrive { }": f"DEF TRIAL_ROBOT SpikeDrive {{ {fields} }}",
        "basicTimeStep 8": "basicTimeStep 2" if profile == "spec" else "basicTimeStep 8",
    }
    for old, new in replacements.items():
        if template.count(old) != 1:
            raise ValueError(f"unexpected course world structure: {old!r}")
        template = template.replace(old, new)
    return template + ('\nRobot { supervisor TRUE controller "trial_supervisor" '
                       'children [ Receiver { name "trial status" channel 43 } ] }\n')


def run_trial(args, project, world, destination, case, gains):
    destination.mkdir()
    log = destination / "drive.csv"
    report = destination / "supervisor.json"
    env = {**os.environ, "ET_SIM_QUIT": "0", "ET_SIM_LINE_TRACE": "1", "ET_SIM_TRIAL": "1",
           "ET_SIM_LOG": str(log), "ET_TRIAL_RESULT": str(report), "ET_TRIAL_SIDE": case["side"],
           "ET_TRIAL_SEED": str(case["seed"]), "ET_TRIAL_COLOR_NOISE": str(case["color_noise_pct"]),
           "ET_TRIAL_SIM_TIMEOUT": str(args.sim_timeout)}
    for name, value in zip(PID_NAMES, gains):
        key = f"ET_TRIAL_{name.upper()}"
        env.pop(key, None)
        if value is not None:
            env[key] = str(value)
    command = [args.webots, "--batch", "--mode=fast", "--no-rendering", "--minimize", "--stdout", "--stderr",
               str(world)]
    start = time.monotonic()
    status = None
    result = dict(reason="missing_report", simulation_s=None, checkpoints=None)
    with (destination / "webots.log").open("wb") as console:
        try:
            process = subprocess.Popen(command, cwd=project, env=env, stdout=console, stderr=subprocess.STDOUT,
                                       start_new_session=True)
        except OSError as error:
            console.write(str(error).encode())
            result["reason"] = "launch_error"
        else:
            try:
                status = process.wait(timeout=args.wall_timeout)
            except (subprocess.TimeoutExpired, KeyboardInterrupt) as error:
                # Stop Webots and its spawned controllers together.
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait()
                if isinstance(error, KeyboardInterrupt):
                    raise
                result["reason"] = "wall_timeout"
            else:
                if status != 0:
                    result["reason"] = "webots_exit"
                elif report.exists():
                    try:
                        recorded = json.loads(report.read_text(encoding="utf-8"))
                        reason, seconds, checkpoints = (recorded[key] for key in result)
                        if not isinstance(reason, str) or not math.isfinite(seconds) or checkpoints not in range(4):
                            raise ValueError("invalid supervisor report")
                        result = recorded
                    except (KeyError, TypeError, ValueError):
                        result["reason"] = "invalid_report"
    if result["reason"] in {"simulation_timeout", "missing_report", "webots_exit"}:
        text = (destination / "webots.log").read_text(encoding="utf-8", errors="replace").lower()
        if any("basic_drive" in line and any(mark in line for mark in ("crashed", "exited with", "cannot start"))
               for line in text.splitlines()):
            result["reason"] = "controller_exit"
    return {**case, **result, "wall_s": round(time.monotonic() - start, 4), "webots_exit_code": status}


def statistics_for(group, rows):
    times = sorted(row["simulation_s"] for row in rows if row["reason"] == "finished")
    failures = Counter(row["reason"] for row in rows if row["reason"] != "finished")
    attempts = len(rows)
    rate = len(times) / attempts
    z = 1.96
    center = (rate + z**2 / (2 * attempts)) / (1 + z**2 / attempts)
    radius = z * math.sqrt(rate * (1 - rate) / attempts + z**2 / (4 * attempts**2)) / (1 + z**2 / attempts)
    return dict(group=group, attempts=attempts, finished=len(times), finish_rate=rate,
                finish_rate_ci_low=max(0.0, center - radius), finish_rate_ci_high=min(1.0, center + radius),
                median_s=statistics.median(times) if times else None,
                p90_s=times[math.ceil(0.9 * len(times)) - 1] if times else None,
                infra_failures=sum(failures[key] for key in INFRA_FAILURES),
                failures=json.dumps(failures, sort_keys=True))


def write_csv(path, rows):
    if rows:
        with path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


def draw_chart(path, summaries):
    height = 64 + 46 * len(summaries)
    max_time = max((row["median_s"] or 0 for row in summaries), default=0) or 1
    elements = [f'<svg xmlns="http://www.w3.org/2000/svg" width="820" height="{height}" viewBox="0 0 820 {height}">',
                '<rect width="100%" height="100%" fill="#f5f7fa"/>',
                '<g font-family="sans-serif" font-size="14" fill="#182331">',
                '<text x="180" y="30">Finish rate</text><text x="510" y="30">Median finish time (s)</text>']
    for index, row in enumerate(summaries):
        y = 56 + 46 * index
        rate = row["finish_rate"]
        median = row["median_s"]
        elements.append(f'<text x="12" y="{y + 15}">{escape(row["group"])}</text>')
        for x, width, color in ((180, rate * 205, "#12635f"), (510, (median or 0) / max_time * 205, "#315e9e")):
            elements.append(f'<rect x="{x}" y="{y}" width="205" height="20" fill="#d9e2ec"/>')
            elements.append(f'<rect x="{x}" y="{y}" width="{width:.2f}" height="20" fill="{color}"/>')
        time_label = f"{median:.2f}" if median is not None else "n/a"
        elements.append(f'<text x="391" y="{y + 15}">{rate:.0%}</text><text x="721" y="{y + 15}">{time_label}</text>')
    path.write_text("\n".join(elements + ["</g></svg>"]), encoding="utf-8")


def compare(output, current, baseline):
    pairs = []
    for after, before in zip(current, baseline):
        if after["scenario"] != before["scenario"]:
            raise RuntimeError("comparison cases do not match")
        both_finished = after["reason"] == before["reason"] == "finished"
        pairs.append(dict(scenario=after["scenario"], side=after["side"], seed=after["seed"],
                          before=before["reason"], after=after["reason"],
                          before_s=before["simulation_s"], after_s=after["simulation_s"],
                          delta_s=round(after["simulation_s"] - before["simulation_s"], 6) if both_finished else None))
    write_csv(output / "comparison.csv", pairs)


def main():
    args = arguments()
    grid = list(product(args.kp, args.ki, args.kd))
    count = args.validation_trials if args.validation_trials is not None else (5 if len(grid) > 1 else 0)
    output = (args.output or ROOT / "logs" / f"trials-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}").resolve()
    output.mkdir(parents=True, exist_ok=False)
    training = scenarios(args, args.trials, args.seed)
    validation = scenarios(args, count, f"validation:{args.seed}", args.trials)
    template = (ROOT / "worlds/basic_2026.wbt").read_text(encoding="utf-8")
    source = [args.controller] + ([args.baseline_controller] if args.baseline_controller else [])
    manifest = dict(seed=args.seed, profile=args.profile, side=args.side, nominal=args.nominal,
                    battery_percent=args.battery_percent,
                    sim_timeout=args.sim_timeout, wall_timeout=args.wall_timeout, grid=grid,
                    training=training, validation=validation, webots=args.webots,
                    controllers=[dict(path=str(binary.resolve()), sha256=hashlib.sha256(binary.read_bytes()).hexdigest())
                                 for binary in source], world_sha256=hashlib.sha256(template.encode()).hexdigest())
    metadata = output / "experiment.json"
    metadata.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    summaries = []
    print(f"Results: {output}", flush=True)
    with tempfile.TemporaryDirectory(prefix="et-trials-") as temp, (output / "trials.csv").open(
            "w", newline="", encoding="utf-8") as table:
        project = Path(temp)
        for name in ("protos", "textures", "meshes"):
            (project / name).symlink_to(ROOT / name, target_is_directory=True)
        controller = project / "controllers/basic_drive/basic_drive"
        controller.parent.mkdir(parents=True)
        supervisor = project / "controllers/trial_supervisor"
        supervisor.symlink_to(ROOT / "controllers/trial_supervisor", target_is_directory=True)
        (project / "worlds").mkdir()
        world = project / "worlds/trial.wbt"
        writer = None

        def evaluate(label, cases, gains):
            nonlocal writer
            rows = []
            group = output / label
            group.mkdir()
            for case in cases:
                world.write_text(world_for(template, case, args.profile), encoding="utf-8")
                result_dir = group / f"{case['scenario']:04d}"
                row = dict(group=label, **dict(zip(PID_NAMES, gains)),
                           **run_trial(args, project, world, result_dir, case, gains),
                           log=str(result_dir.relative_to(output) / "drive.csv"))
                rows.append(row)
                if writer is None:
                    writer = csv.DictWriter(table, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow(row)
                table.flush()
                print(f"{label} #{case['scenario']} {case['side']}: {row['reason']} ({row['simulation_s']} s)",
                      flush=True)
            summaries.append(statistics_for(label, rows))
            write_csv(output / "summary.csv", summaries)
            draw_chart(output / "summary.svg", summaries)
            return rows

        shutil.copy2(args.controller, controller)
        runs = [evaluate(f"pid-{index + 1}", training, gains) for index, gains in enumerate(grid)]
        eligible = [index for index, row in enumerate(summaries) if row["infra_failures"] == 0]
        if not eligible:
            print("No comparable candidate completed its trial set; check webots.log files.")
            return 1
        best = max(eligible, key=lambda index: (summaries[index]["finish_rate"],
                   -(summaries[index]["median_s"] or math.inf)))
        if len(grid) > 1 and summaries[best]["finished"] == 0:
            print("No PID candidate finished; the trial and summary logs are available.")
            return int(any(row["infra_failures"] for row in summaries))
        chosen = grid[best]
        manifest["selected"] = dict(group=f"pid-{best + 1}", gains=dict(zip(PID_NAMES, chosen)))
        metadata.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
        current = evaluate("validation", validation, chosen) if validation else runs[best]
        if args.baseline_controller:
            shutil.copy2(args.baseline_controller, controller)
            baseline_gains = chosen if len(grid) == 1 else (None,) * 3
            baseline = evaluate("baseline", validation or training, baseline_gains)
            compare(output, current, baseline)
    return int(any(row["infra_failures"] for row in summaries))


if __name__ == "__main__":
    raise SystemExit(main())
