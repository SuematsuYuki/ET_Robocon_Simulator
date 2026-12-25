"""Verify that the CAD arm and its color sensor move with the existing actuator."""

from pathlib import Path
import subprocess
import sys
import tempfile


CONTROLLER = """\
from controller import Supervisor

robot = Supervisor()
period = int(robot.getBasicTimeStep())
arm = robot.getDevice('arm motor')
encoder = robot.getDevice('arm encoder')
camera = robot.getSelf().getFromProtoDef('GROUND_COLOR')
encoder.enable(period)
robot.step(16 * period)
neutral_height = camera.getPosition()[2]
arm.setVelocity(1.0)
arm.setPosition(-0.4)
robot.step(125 * period)
raised = encoder.getValue()
raised_height = camera.getPosition()[2]
arm.setPosition(0.0)
robot.step(125 * period)
restored = encoder.getValue()
success = (abs(raised + 0.4) < 0.03 and raised_height - neutral_height > 0.004
           and abs(restored) < 0.03 and abs(camera.getPosition()[2] - neutral_height) < 0.003)
print(f'Arm: {raised:.3f} -> {restored:.3f} rad; optical window raised '
      f'{(raised_height - neutral_height) * 1000:.2f} mm', flush=True)
robot.simulationQuit(0 if success else 1)
robot.step(period)
"""


def main(webots, source):
    with tempfile.TemporaryDirectory(prefix="et-rehacks-arm-") as directory:
        project = Path(directory)
        for name in ("protos", "meshes"):
            (project / name).symlink_to(source / name, target_is_directory=True)
        (project / "worlds").mkdir()
        controller = project / "controllers" / "arm_check"
        controller.mkdir(parents=True)
        (controller / "arm_check.py").write_text(CONTROLLER)
        world = project / "worlds" / "arm.wbt"
        base = (source / "worlds" / "validation.wbt").read_text()
        world.write_text(base.replace("DEF SPIKE SpikeDrive {", 'DEF SPIKE SpikeDrive {\n  controller "arm_check"', 1))
        result = subprocess.run(
            [webots, "--batch", "--mode=fast", "--no-rendering", "--minimize", "--stdout", "--stderr", str(world)],
            capture_output=True, text=True, timeout=90,
        )
        output = result.stdout + result.stderr
        if result.returncode or "Arm:" not in output or "ERROR:" in output:
            raise RuntimeError(output)
        print(output)


if __name__ == "__main__":
    main(sys.argv[1], Path(sys.argv[2]))
