"""Local Pegasus Iris and PX4 software-in-the-loop simulator session."""
import argparse
import os
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--seconds", type=int, default=60, choices=range(1, 3601), metavar="1..3600")
    args = parser.parse_args()
    sys.argv = sys.argv[:1]
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": args.headless, "multi_gpu": False, "width": 800, "height": 450})
    world = None
    try:
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import FixedCuboid
        from pegasus.simulator.params import ROBOTS
        from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
        from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
        from pegasus.simulator.logic.backends.px4_mavlink_backend import (
            PX4MavlinkBackend, PX4MavlinkBackendConfig,
        )
        import numpy as np

        interface = PegasusInterface()
        world = World(**interface._world_settings)
        interface._world = world
        world.scene.add(FixedCuboid(prim_path="/World/Pad", name="pad",
                                    position=np.array([0., 0., -.05]),
                                    scale=np.array([20., 20., .1])))
        config = MultirotorConfig()
        config.backends = [PX4MavlinkBackend(PX4MavlinkBackendConfig({
            "vehicle_id": 0, "px4_autolaunch": True, "px4_dir": os.environ["PX4_ROOT"],
            "px4_vehicle_model": "gazebo-classic_iris",
        }))]
        drone = Multirotor("/World/quadrotor", ROBOTS["Iris"], 0, [0., 0., .15],
                           [0., 0., 0., 1.], config=config)
        if not args.headless:
            interface.set_viewport_camera([2., -2., 1.5], [0., 0., .2])
        world.reset()
        world.play()
        print("SIMULATION RESULTS | Pegasus Iris | PX4 SITL requested | no arm commands", flush=True)
        start = world.current_time
        while app.is_running() and world.current_time - start < args.seconds:
            world.step(render=not args.headless)
            if world.is_stopped():
                break
        print(f"Simulator advanced {world.current_time - start:.3f} s. Check PX4 telemetry separately.")
    finally:
        try:
            if world is not None:
                world.stop()
        finally:
            app.close()


if __name__ == "__main__":
    main()
