"""Exercise the batch runner, trial Supervisor, and repeatable run boundary."""

import csv
from pathlib import Path
import subprocess
import sys
import tempfile


def results(directory):
    with (directory / "trials.csv").open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def main(runner, webots, controller):
    command = [sys.executable, runner, "--webots", webots, "--controller", controller,
               "--trials", "1", "--side", "L", "--nominal"]
    with tempfile.TemporaryDirectory(prefix="et-trial-smoke-") as temp:
        output = Path(temp) / "paired"
        subprocess.run(command + ["--baseline-controller", controller, "--output", str(output)], check=True)
        after, before = results(output)
        assert after["reason"] == before["reason"] == "finished"
        assert after["seed"] == before["seed"]
        assert (output / after["log"]).read_bytes() == (output / before["log"]).read_bytes()
        assert (output / "summary.svg").is_file()
        assert (output / "comparison.csv").is_file()

        output = Path(temp) / "timeout"
        subprocess.run(command + ["--sim-timeout", "0.08", "--output", str(output)], check=True)
        assert results(output)[0]["reason"] == "simulation_timeout"


if __name__ == "__main__":
    main(*sys.argv[1:])
