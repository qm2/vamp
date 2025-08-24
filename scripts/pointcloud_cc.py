import numpy as np
from pathlib import Path
import pandas as pd
import random
import copy
import vamp
import time
from fire import Fire
from vamp import pybullet_interface as vpb

def main(
    variation: float = 0.01,
    radius: float = 0.2,
    planner: str = "rrtc",
    sampler_name: str = "halton",  # Sampler to use.
    skip_rng_iterations: int = 0,  # Skip a number of RNG iterations
    **kwargs,
    ):

    (vamp_module, planner_func, plan_settings,
     simp_settings) = vamp.configure_robot_and_planner_with_kwargs("stretch", planner, **kwargs)

    sampler = getattr(vamp_module, sampler_name)()
    sampler.skip(skip_rng_iterations)

    robot_dir = Path(__file__).parent.parent / 'resources' / 'stretch'
    sim = vpb.PyBulletSimulator(
        str(robot_dir / f"stretch_spherized.urdf"), vamp.ROBOT_JOINTS['stretch'], True
        )

    # TESTING 
    # COLLISION CHECKING OF ONE CONFIGURATIONS
    # Starting configuration
    test = [0., 0., 0., 0.4, 0., 0., 0., 0., 0., 0., 0., 0., 0.]
    env = vamp.Environment()

    # Createa a random pointcloud
    pointcloud = np.array([[0.5, 0, 0.2],
                      [0.5, 0.1, 0.2],
                      [0.5, -0.1, 0.2]], dtype=np.float32)

    print("BEFORE ADDING OBSTACLES: ", vamp.stretch.validate(test, env))

    r_min = 0.006
    r_max = 0.105
    POINT_RADIUS = 0.0025
    build_time = env.add_pointcloud(pointcloud, r_min, r_max, POINT_RADIUS)

    print("AFTER ADDING OBSTACLES: ", vamp.stretch.validate(test, env))

    # Visualize in pybullet
    sim.set_joint_positions(test)
    for sphere in pointcloud:
        sim.add_sphere(POINT_RADIUS, sphere)

    # Hold on the pybullet window
    time.sleep(10)



if __name__ == "__main__":
    Fire(main)
