"""Render aligned views of the two hku_main_building map exports without registration."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation


BACKGROUND = "#09121f"
TEXT = "#e6eff7"
EARLY = "#48dcf3"
LATE = "#ffab54"


def read_xyz(path):
    points = o3d.io.read_point_cloud(str(path))
    if not points.has_points():
        raise ValueError(f"Empty or missing cloud: {path}")
    return np.asarray(points.points)


def overview(folder):
    # Aggregate height and density in identical 15 cm bins in the original world frame.
    points = read_xyz(folder / "lins_map.pcd")
    extent = (-45, 150, -55, 140)
    size = 1300
    count = np.zeros(size * size)
    height = np.zeros_like(count)
    for offset in range(0, len(points), 500000):
        x, y, z = points[offset:offset+500000].T
        col = np.floor((x - extent[0]) / 0.15).astype(int)
        row = np.floor((y - extent[2]) / 0.15).astype(int)
        valid = (col >= 0) & (col < size) & (row >= 0) & (row < size)
        index = row[valid] * size + col[valid]
        count += np.bincount(index, minlength=count.size)
        height += np.bincount(index, weights=-z[valid], minlength=count.size)
    mean = height / np.maximum(count, 1)
    colors = plt.get_cmap("turbo")(np.clip((mean + 4) / 32, 0, 1))[:, :3]
    strength = np.minimum(np.log1p(count) / np.log(18), 1)
    image = blend(colors, strength)
    return image.reshape(size, size, 3), extent


def blend(colors, strength):
    background = np.array(matplotlib.colors.to_rgb(BACKGROUND))
    return background + (colors - background) * strength[:, None]


def revisit(folder):
    # Pose rows and PCD file numbers are written together at marginalization.
    frames = folder / "PointClouds"
    poses = np.loadtxt(frames / "lidar_pose.csv", ndmin=2)
    extent = (-1, 19, -2, 6)
    width, height = 1200, 480
    layers = []
    for mask in (poses[:, 0] <= poses[0, 0] + 25, poses[:, 0] >= poses[-1, 0] - 25):
        counts = np.zeros((width, height))
        for i in np.flatnonzero(mask):
            pose = poses[i]
            local = read_xyz(frames / "pcd" / f"{i}.pcd")
            world = Rotation.from_quat(pose[4:8]).apply(local) + pose[1:4]
            x, y, z = world.T
            section = np.abs(y) <= 2
            counts += np.histogram2d(x[section], -z[section], bins=counts.shape,
                                     range=[extent[:2], extent[2:]])[0]
        layers.append(np.minimum(np.log1p(counts.T) / np.log(12), 1))
    rgb = np.broadcast_to(matplotlib.colors.to_rgb(BACKGROUND), (height, width, 3)).copy()
    for layer, color in zip(layers, (EARLY, LATE)):
        rgb += layer[..., None] * matplotlib.colors.to_rgb(color)
    return np.minimum(rgb, 1), extent


def draw(axis, view, length):
    image, extent = view
    axis.imshow(image, extent=extent, origin="lower", interpolation="antialiased")
    axis.set_axis_off()
    x = extent[0] + 0.055 * (extent[1] - extent[0])
    y = extent[2] + 0.075 * (extent[3] - extent[2])
    axis.plot([x, x + length], [y, y], color="white", lw=2)
    axis.text(x + length / 2, y + (extent[3] - extent[2]) * 0.03, f"{length} m",
              color="white", fontsize=10, ha="center")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ff", type=Path, help="FF run directory containing lins_map.pcd")
    parser.add_argument("ba", type=Path, help="BA run directory containing lins_map.pcd")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    fig = plt.figure(figsize=(14, 11.5), facecolor=BACKGROUND)
    for left, name, folder in [(0.025, "FF-LINS", args.ff), (0.515, "BA-LINS", args.ba)]:
        fig.text(left + 0.23, 0.948, name, color=TEXT, weight="bold", fontsize=19, ha="center")
        draw(fig.add_axes([left, 0.375, 0.46, 0.56]), overview(folder), 25)
        draw(fig.add_axes([left, 0.024, 0.46, 0.224]), revisit(folder), 2)
    bar = fig.colorbar(plt.cm.ScalarMappable(norm=plt.Normalize(-4, 28), cmap="turbo"),
                       cax=fig.add_axes([0.36, 0.36, 0.28, 0.009]), orientation="horizontal")
    bar.set_ticks([-4, 4, 12, 20, 28])
    bar.ax.tick_params(colors=TEXT, labelsize=9, length=0)
    bar.outline.set_visible(False)
    fig.text(0.345, 0.36, "Height (m)", color=TEXT, ha="right", fontsize=10)
    fig.text(0.47, 0.274, "Start area   /   vertical section", color=TEXT, ha="right", fontsize=13)
    fig.text(0.5, 0.274, "First 25 s", color=EARLY, fontsize=12)
    fig.text(0.61, 0.274, "Last 25 s", color=LATE, fontsize=12)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=160)


if __name__ == "__main__":
    main()
