"""Run the controller with no robot attached (EchoIO), on any computer: checks the bundles load and times each step.

    python deploy/dry_run.py            # greet, walk, turn, stop, crouch, sit; prints mode changes and step time

Run it on the robot's computer before connecting motors: a control step must fit well inside 20 ms.
"""

import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from gom_runtime import Controller, EchoIO  # noqa: E402


def main():
    controller = Controller.from_folder(HERE / "bundles")
    io = EchoIO(controller.start_pose(), controller.dt)
    controller.start(io.read())
    plan = {0.5: lambda: controller.greet("wave"), 7.0: lambda: controller.walk(0.15), 11.0: lambda: controller.turn(90),
            15.0: controller.stop, 16.0: lambda: controller.crouch(0.04), 20.0: controller.sit}
    times = []
    for i in range(round(26 / controller.dt)):
        t = round(i * controller.dt, 2)
        if t in plan:
            plan[t]()
        sensors = io.read()
        start = time.perf_counter()
        targets = controller.step(sensors)
        times.append(time.perf_counter() - start)
        io.write(targets)
    for when, message in controller.events:
        print(f"{when:6.2f} s  {message}")
    times.sort()
    print(f"control step: median {1000 * times[len(times) // 2]:.2f} ms, worst {1000 * times[-1]:.2f} ms "
          f"(budget {1000 * controller.dt:.0f} ms)")


if __name__ == "__main__":
    main()
