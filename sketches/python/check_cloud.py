"""Clouds against NumPy, SciPy, Open3D and small_gicp, all on one processor.

pip install scipy open3d small-gicp
Give it the folder of Open3D's DemoICPPointClouds.zip to try real clouds of a depth camera too.
"""

import os
import sys
import time

if hasattr(os, "sched_setaffinity"):
    os.sched_setaffinity(0, {0})  # Open3D takes no notice of OMP_NUM_THREADS

import numpy as np
import open3d as o3d
import small_gicp
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from thunderjaw import sim
from thunderjaw.cloud import CloudIndex, Clusters, Icp, Normals, PlaneFit, RadiusOutliers, Registration, StatisticalOutliers, Voxels
from thunderjaw.core import PointCloud, Rng, Transform3

np.set_printoptions(precision=4, suppress=True)


def timed(f, *args, **kwargs):
    best = np.inf
    for _ in range(3):
        start = time.perf_counter()
        out = f(*args, **kwargs)
        best = min(best, time.perf_counter() - start)
        if best > 0.2:
            break
    return out, 1000 * best


def o3(cloud):
    made = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(cloud.points.copy()))  # it takes no read-only array
    if cloud.normals is not None:
        made.normals = o3d.utility.Vector3dVector(cloud.normals.copy())
    return made


def scene():
    world = sim.World()
    for x, y, w, h in [(10, -0.1, 20, 0.2), (10, 14.1, 20, 0.2), (-0.1, 7, 0.2, 14), (20.1, 7, 0.2, 14)]:
        world.add_box(size=(w, h, 2.0), pose=Transform3.from_translation(x, y, 1.0))
    rng = np.random.default_rng(4)
    for x, y, yaw in zip(rng.uniform(2, 18, 12), rng.uniform(2, 12, 12), rng.uniform(0, 3, 12)):
        if np.hypot(x - 9, y - 7) > 1.5:
            world.add_box(size=(0.8, 0.6, 1.0), pose=Transform3.from_yaw_pitch_roll(yaw, 0, 0, (x, y, 0.5)))
    simulation = sim.Simulation(world, step=0.01, seed=3)
    here = Transform3.from_yaw_pitch_roll(0.3, 0.0, 0.0, (9.0, 7.0, 0.5))
    moved = Transform3.from_yaw_pitch_roll(0.12, 0.0, 0.0, (0.35, -0.2, 0.0))
    rings = list(np.radians(np.linspace(-25, 15, 64)))
    eyes = []
    for name, at in [("a", here), ("b", here * moved)]:
        robot = simulation.add_robot(name, sim.Omni(), start=Transform3.from_translation(-50.0, 0.0, 0.0))
        eyes.append(robot.mount("lidar", sim.Lidar3(rings, beams=1024), hz=100, at=Transform3.from_translation(50.0, 0.0, 0.0) * at))
    report = simulation.run(seconds=0.02)
    return *(report.readings_of(eye)[-1].value for eye in eyes), moved


def index(cloud):
    points = cloud.points
    (ours, build), (theirs, build2) = timed(CloudIndex, cloud), timed(cKDTree, points)
    places = points[::3] + np.random.default_rng(1).normal(size=points[::3].shape) * 0.2
    (found, far), ask = timed(ours.nearest, places, 8)
    (far2, found2), ask2 = timed(theirs.query, places, 8)
    assert np.allclose(far, far2, atol=1e-12) and (found == found2).mean() > 0.9999
    found, far = ours.nearest(places, 8, within=0.1)
    far2, found2 = theirs.query(places, 8, distance_upper_bound=0.1)
    assert ((found < 0) == np.isinf(far2)).all() and np.allclose(far, far2)
    for place in places[::200]:
        assert set(ours.within(place, 0.5)) == set(theirs.query_ball_point(place, 0.5))
    print(f"index of {len(points)}: built in {build:.1f} ms (SciPy {build2:.1f}); 8 nearest of {len(places)} places {ask:.1f} ms (SciPy {ask2:.1f})")


def thinning(cloud):
    points = cloud.points
    (ours, took), (theirs, took2) = timed(Voxels(0.1).thin, cloud), timed(small_gicp.voxelgrid_sampling, points, 0.1)
    _, which, count = np.unique(np.floor(points / 0.1).astype(int), axis=0, return_inverse=True, return_counts=True)
    means = np.stack([np.bincount(which.ravel(), points[:, k]) / count for k in range(3)], axis=1)
    order = lambda p: p[np.lexsort(p.T)]
    assert np.abs(order(ours.points) - order(means)).max() < 1e-12
    _, took3 = timed(o3(cloud).voxel_down_sample, 0.1)
    other = theirs.points()[:, :3]
    print(f"voxels: {len(ours)} points in {took:.1f} ms, small_gicp {len(other)} in {took2:.1f}, Open3D in {took3:.1f}")
    assert np.abs(cKDTree(other).query(ours.points)[0]).max() < 1e-9 or abs(len(other) / len(ours) - 1) < 0.02


def outliers(cloud):
    stray = np.random.default_rng(2).uniform([-9, -7, -0.5], [11, 7, 1.5], size=(500, 3))
    cloud = cloud + PointCloud(stray)
    tree, ours = cKDTree(cloud.points), CloudIndex(cloud)
    keep, took = timed(StatisticalOutliers(10, 2.0).keep, ours)
    (_, keep2), took2 = timed(o3(cloud).remove_statistical_outlier, 11, 2.0)
    print(f"statistical outliers: {len(keep)} kept in {took:.1f} ms, Open3D {len(keep2)} in {took2:.1f}, {len(np.setxor1d(keep, keep2))} differ")
    assert len(np.setxor1d(keep, keep2)) <= 3
    keep = RadiusOutliers(0.05, per_metre=0.04, least=3).keep(ours)
    count = tree.query_ball_point(cloud.points, 0.05 + 0.04 * np.linalg.norm(cloud.points, axis=1), return_length=True)
    assert (keep == np.flatnonzero(count > 3)).all()


def normals(cloud):
    index = CloudIndex(cloud)
    all_of_them, took = timed(Normals(20, reach=1.0, sure=np.inf).estimate, index)
    theirs = o3(cloud)
    _, took2 = timed(theirs.estimate_normals, o3d.geometry.KDTreeSearchParamHybrid(radius=1.0, max_nn=20))
    theirs = np.asarray(theirs.normals)
    angle = np.degrees(np.arccos(np.clip(np.abs((all_of_them * theirs).sum(axis=1)), 0, 1)))
    print(f"normals: {took:.0f} ms, Open3D {took2:.0f}; {(angle < 0.01).mean():.4%} the same, the furthest {angle.max():.3f} degrees apart")
    assert (angle < 0.01).mean() > 0.999
    assert ((all_of_them * -cloud.points).sum(axis=1) >= 0).all()
    kept = Normals().estimate(index)
    given = (kept != 0).any(axis=1)
    assert np.array_equal(kept[given], all_of_them[given])
    print(f"  the default gives {given.mean():.0%} of them")


def planes(cloud):
    found, took = timed(PlaneFit().find, cloud, Rng(1))
    (theirs, inliers), took2 = timed(o3(cloud).segment_plane, 0.05, 3, 1000)
    theirs = np.array(theirs) * np.sign(theirs[2])
    print(f"plane: {found.plane.normal} at {found.plane.offset:.3f}, {len(found.points)} points in {took:.1f} ms; Open3D {theirs[:3]} at {-theirs[3]:.3f}, {len(inliers)} in {took2:.1f}")
    assert found.plane.normal @ theirs[:3] > 0.9999 and len(found.points) >= 0.999 * len(inliers)
    return cloud.without(found.points)


def clusters(cloud):
    index = CloudIndex(cloud)
    ours, took = timed(Clusters(0.2, per_metre=0.0, least=1).find, index)
    pairs = cKDTree(cloud.points).query_pairs(0.2, output_type="ndarray")
    count, label = connected_components(coo_matrix((np.ones(len(pairs)), pairs.T), shape=(len(cloud),) * 2), directed=False)
    assert count == len(ours) and sum(len(c.points) for c in ours) == len(cloud)
    assert all(len(set(label[c.points])) == 1 for c in ours)
    theirs, took2 = timed(o3(cloud).cluster_dbscan, 0.2, 1)
    assert max(theirs) + 1 == count
    print(f"clusters: {count} in {took:.1f} ms, Open3D's DBSCAN {took2:.1f}")


def apart(found, truth):
    off = np.linalg.inv(truth) @ found
    return round(1000 * float(np.linalg.norm(off[:3, 3])), 2), round(1000 * float(np.linalg.norm(off[:3, :3] - np.eye(3))) / 2**0.5, 2)


def align(name, moving, fixed, truth, guess, reach=1.0, close=0.2, voxel=0.1):
    thin = Voxels(voxel).thin
    a, b = thin(fixed), thin(moving)
    start = time.perf_counter()
    index = Normals(reach=10 * voxel).add_to(CloudIndex(a))
    ready = 1000 * (time.perf_counter() - start)
    found, took = timed(Icp(reach=reach, close=close, steps=100).align, b, index, guess=guess)
    print(f"{name}: {len(b)} on {len(a)} points; ours {took:.0f} ms and {ready:.0f} to get ready, {found.steps} steps, off by {apart(found.fixed_to_moving.matrix, truth.matrix)} mm, mrad; overlap {found.overlap:.2f}, error {found.error:.4f}")
    target = o3(a)
    target.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=10 * voxel, max_nn=20))
    for limit in (reach, close):
        way = o3d.pipelines.registration.TransformationEstimationPointToPlane()
        stop = o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=50)
        theirs, took = timed(o3d.pipelines.registration.registration_icp, o3(b), target, limit, guess.matrix, way, stop)
        print(f"  Open3D, partners within {limit}: {took:.0f} ms, off by {apart(theirs.transformation, truth.matrix)}")
    for kind in ("PLANE_ICP", "GICP"):
        theirs, took = timed(small_gicp.align, a.points, b.points, guess.matrix, registration_type=kind, downsampling_resolution=voxel / 100, max_correspondence_distance=reach, num_threads=1)
        print(f"  small_gicp {kind}: {took:.0f} ms with getting ready, {theirs.iterations} steps, off by {apart(theirs.T_target_source, truth.matrix)}")
    return found


def real(folder):
    """A room as a depth camera saw it, with the first guess and the answer of Open3D's own tutorial."""
    clouds = []
    for name in ("cloud_bin_0.pcd", "cloud_bin_1.pcd"):
        clouds.append(PointCloud(np.asarray(o3d.io.read_point_cloud(f"{folder}/{name}").points)))
    guess = np.array([[0.862, 0.011, -0.507, 0.5], [-0.139, 0.967, -0.215, 0.7], [0.487, 0.255, 0.835, -1.4], [0, 0, 0, 1]])
    guess[:3, :3] = np.linalg.svd(guess[:3, :3])[0] @ np.linalg.svd(guess[:3, :3])[2]
    # As good as it gets: all points, partners within 2 cm.
    whole = o3(clouds[1])
    whole.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30))
    way = o3d.pipelines.registration.TransformationEstimationPointToPlane()
    long = o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=200)
    best = o3d.pipelines.registration.registration_icp(o3(clouds[0]), whole, 0.02, guess, way, long)
    truth = Transform3.from_matrix(best.transformation)
    print(f"a real room; the tutorial's guess is off by {apart(guess, truth.matrix)} mm, mrad")
    for worse in (0.0, 0.3):
        start = Transform3.from_matrix(guess) * Transform3.from_yaw_pitch_roll(worse, worse, 0.0, (worse, 0.0, 0.0))
        found = align(f"guess worse by {worse} m and rad", clouds[0], clouds[1], truth, start, close=0.05, voxel=0.03)
        assert found.settled and apart(found.fixed_to_moving.matrix, truth.matrix)[0] < 10


if __name__ == "__main__":
    first, second, moved = scene()
    index(first)
    thinning(first)
    outliers(first)
    normals(first)
    rest = planes(first)
    clusters(rest)
    for shift, turn in [(0.1, 0.05), (0.6, 0.25)]:
        guess = moved * Transform3.from_yaw_pitch_roll(turn, 0.0, 0.0, (shift, -0.4 * shift, 0.0))
        found = align(f"guess off by {shift} m and {turn} rad", second, first, moved, guess)
        assert found.settled and apart(found.fixed_to_moving.matrix, moved.matrix)[0] < 5
    if sys.argv[1:]:
        real(sys.argv[1])
