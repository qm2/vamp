import numpy as np
import pandas as pd
import random
import copy
import vamp
import time
import open3d as o3d
from pathlib import Path
from fire import Fire
from vamp import pybullet_interface as vpb


def remove_floor_and_ceiling(pts, margin=0.05):
    # Compute z range
    zmin, zmax = pts[:, 2].min(), pts[:, 2].max()

    # Keep only points between (zmin+margin, zmax-margin)
    mask = (pts[:, 2] > zmin + margin) & (pts[:, 2] < zmax - margin)
    filtered_pts = pts[mask]

    # Build a new point cloud
    filtered_pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(filtered_pts))
    return filtered_pcd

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
    pcd_file = "pointcloud/khronos-sample.pcd"
    pcd = o3d.io.read_point_cloud(pcd_file)
    pts = np.asarray(pcd.points, dtype=np.float32)

    # Remove the floor and ceiling
    q_low, q_high = 0.3, 0.3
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
    POINT_RADIUS = 0.001
    build_time = env.add_pointcloud(filtered_pts, r_min, r_max, POINT_RADIUS)
    sim.draw_pointcloud(filtered_pts)

    # Test different configuration for collision checking
    # Config[0]: x
    # Config[1]: y
    # Config[2]: theta
    # Config[9]: pan
    # Config[10]: tilt

    test = [2, 2, 0.4, 0.4, 0., 0., 0., 0., 0., 0., 0., 0., 0.]
    sim.set_joint_positions(test)
    print("Validate at Test 1: ", vamp.stretch.validate(test, env))
    time.sleep(5)
    test = [6, 4, 1.4, 0.4, 0., 0., 0., 0., 0., 0., 0., 0., 0.]
    sim.set_joint_positions(test)
    print("Validate at Test 2: ", vamp.stretch.validate(test, env))
    time.sleep(10)
    test = [-7, -7, 2.1, 0.4, 0., 0., 0., 0., 0., 0., 0., 0., 0.]
    sim.set_joint_positions(test)
    print("Validate at Test 2: ", vamp.stretch.validate(test, env))
    # Hold on the pybullet window
    time.sleep(100)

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
