"""Judge a single 2026 course trial using Webots ground truth."""

import json
import math
import os
from pathlib import Path

from controller import Supervisor


CHECKPOINTS = ((0.6, 0.96), (1.6, 1.9), (2.45, 0.75))


def observe(supervisor):
    robot = supervisor.getFromDef("TRIAL_ROBOT")
    receiver = supervisor.getDevice("trial status")
    step = int(supervisor.getBasicTimeStep())
    limit = float(os.environ["ET_TRIAL_SIM_TIMEOUT"])
    sign = 1 if os.environ["ET_TRIAL_SIDE"] == "R" else -1
    receiver.enable(step)
    # Each world starts at its sampled pose with fresh controllers and sensor state.
    supervisor.simulationResetPhysics()
    checkpoint = 0
    while supervisor.step(step) != -1:
        now = supervisor.getTime()
        x, y, z = robot.getPosition()
        progress_x = x * sign
        if checkpoint < len(CHECKPOINTS) and math.dist((progress_x, y), CHECKPOINTS[checkpoint]) < 0.23:
            checkpoint += 1

        if not all(math.isfinite(value) for value in (x, y, z)):
            return "invalid_pose", now, checkpoint
        if abs(x) > 3.315 or abs(y) > 2.43 or z < -0.04:
            return "out_of_bounds", now, checkpoint
        if now >= limit:
            return "simulation_timeout", now, checkpoint

        if receiver.getQueueLength():
            phase = receiver.getString().rstrip("\0")
            receiver.nextPacket()
            if phase != "trace_blue_stop":
                reason = {
                    "trace_line_lost": "line_lost", "trace_timeout": "controller_timeout",
                    "controller_error": "controller_error",
                }.get(phase, "unexpected_status")
                return reason, now, checkpoint
            if checkpoint != len(CHECKPOINTS) or not (2.8 < progress_x < 3.0 and -0.16 < y < 0.28):
                return "wrong_marker", now, checkpoint
            velocity = robot.getVelocity()
            stopped = math.hypot(*velocity[:2]) < 0.02 and abs(velocity[5]) < 0.2
            return "finished" if stopped else "failed_to_stop", now, checkpoint
    return "simulation_ended", supervisor.getTime(), checkpoint


def main():
    supervisor = Supervisor()
    reason, seconds, checkpoints = observe(supervisor)
    report = Path(os.environ["ET_TRIAL_RESULT"])
    temporary = report.with_suffix(".tmp")
    temporary.write_text(json.dumps({"reason": reason, "simulation_s": seconds, "checkpoints": checkpoints}),
                         encoding="utf-8")
    temporary.replace(report)
    supervisor.simulationQuit(0)
    supervisor.step(int(supervisor.getBasicTimeStep()))


if __name__ == "__main__":
    main()
