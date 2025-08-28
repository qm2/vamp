import numpy as np
import pandas as pd
import random
import copy
import vamp
import time
import open3d as o3d
import pybullet as pb
from pathlib import Path
from fire import Fire
from vamp import pybullet_interface as vpb


def pybullet_keyboard_interrupt():
    while True:
        keys = pb.getKeyboardEvents()
        if ord(' ') in keys and keys[ord(' ')] & pb.KEY_WAS_TRIGGERED:
            break
        time.sleep(0.01)  # small sleep to avoid busy-waiting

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
    env = vamp.Environment()

    # Load the point cloud from a pcd file
    pcd_file = "pointcloud/isaacsimenv.pcd"
    pcd = o3d.io.read_point_cloud(pcd_file)
    pts = np.asarray(pcd.points, dtype=np.float32)
    # Normalize the z so that the min of z is 0
    pts[:, 2] -= pts[:, 2].min()
    # Print max and min of x, y, z
    print(f"Max x: {pts[:, 0].max()}, Min x: {pts[:, 0].min()}")
    print(f"Max y: {pts[:, 1].max()}, Min y: {pts[:, 1].min()}")
    print(f"Max z: {pts[:, 2].max()}, Min z: {pts[:, 2].min()}")

    # Remove the floor and ceiling
    q_low, q_high = 0.5, 0.0
    z = pts[:, 2]
    filtered_pts = pts[(z > np.quantile(z, q_low)) & (z < np.quantile(z, 1 - q_high))].astype(np.float32, copy=False)
    cx, cy = float(filtered_pts[:, 0].mean()), float(filtered_pts[:, 1].mean())
    filtered_pts[:, 0] -= cx
    filtered_pts[:, 1] -= cy
    # # Visualize using Open3D
    # pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(filtered_pts))
    # o3d.visualization.draw_geometries([pc])
    # return

    # Add point cloud to environment
    r_min = 0.006
    r_max = 0.105
    POINT_RADIUS = 0.025
    build_time = env.add_pointcloud(filtered_pts, r_min, r_max, POINT_RADIUS)
    sim.draw_pointcloud(filtered_pts)

    # Test different configuration for collision checking
    # Config[0]: x
    # Config[1]: y
    # Config[2]: theta
    # Config[9]: pan
    # Config[10]: tilt

    # Sample random robot configurations for the ()

    # test = [2, 2, 0.4, 0.4, 0., 0., 0., 0., 0., 0., 0., 0., 0.]
    # sim.set_joint_positions(test)
    # print("Validate at Test 1: ", vamp.stretch.validate(test, env))
    # pybullet_keyboard_interrupt()

    # test = [3.3, -1.3, 1.4, 0.4, 0., 0., 0., 0., 0., 0., 0., 0., 0.]
    # sim.set_joint_positions(test)
    # print("Validate at Test 2: ", vamp.stretch.validate(test, env))
    # pybullet_keyboard_interrupt()

    # test = [-1.5, -1.5, 0.4, 0.4, 0., 0., 0., 0., 0., 0., 0., 0., 0.]
    # sim.set_joint_positions(test)
    # print("Validate at Test 2: ", vamp.stretch.validate(test, env))
    # pybullet_keyboard_interrupt()

    # base config
    c = [2, 2, 0.4, 0.4, 0., 0., 0., 0., 0., 0., 0., 0., 0.]
    # ranges
    x_min, x_max = -4.4, 5.5
    y_min, y_max = -4.0, 3.9
    theta_min, theta_max = -np.pi, np.pi
    pan_min, pan_max = -3.9, 1.5
    tilt_min, tilt_max = -1.53, 0.79
    while True:
        c[0] = np.random.uniform(x_min, x_max)       # x
        c[1] = np.random.uniform(y_min, y_max)       # y
        c[2] = np.random.uniform(theta_min, theta_max)  # theta
        c[9] = np.random.uniform(pan_min, pan_max)      # camera pan
        c[10] = np.random.uniform(tilt_min, tilt_max)   # camera tilt
        sim.set_joint_positions(c)
        validate = vamp.stretch.validate(c, env)
        print("Validate: ", validate)
        pybullet_keyboard_interrupt()


    # # Benchmarking for the speed purpose
    # # Get the number of points
    # num_points = filtered_pts.shape[0]
    # print(f"Number of points in the filtered point cloud: {num_points}")
    # # Run collision checking many times and get averate speed
    # test = [6, 4, 1.4, 0.4, 0., 0., 0., 0., 0., 0., 0., 0., 0.]
    # N = 1
    # t0 = time.perf_counter()
    # for _ in range(N):
    #     _ = vamp.stretch.validate(test, env)
    # dt = time.perf_counter() - t0
    # print(f"Ran {N} checks in {dt:.3f}s  ->  {N/dt:.1f} checks/s  ({1e6*dt/N:.1f} µs/check)")





if __name__ == "__main__":
    Fire(main)
