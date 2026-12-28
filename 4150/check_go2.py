"""Run with --stock and without it to compare the same Go2 standing pose."""

import argparse
import shutil
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from PIL import Image

import genesis as gs


def compare(urdf, output):
    scene = gs.Scene(
        sim_options=gs.options.SimOptions(
            dt=0.005,
        ),
        vis_options=gs.options.VisOptions(
            shadow=False,
            background_color=(0.78, 0.82, 0.87),
            ambient_light=(0.5, 0.5, 0.5),
        ),
        show_viewer=False,
    )
    try:
        dog = scene.add_entity(
            gs.morphs.URDF(
                pos=(0, 0, 0.42),
                file=str(urdf),
                merge_fixed_links=False,
            ),
        )
        camera = scene.add_camera(
            res=(640, 480),
            fov=21,
            near=0.01,
        )
        scene.build()
        indices, angles = [], []
        for leg in ("FL", "FR", "RL", "RR"):
            for key, angle in (
                ("hip", 0.1 if leg.endswith("L") else -0.1),
                ("thigh", 0.8 if leg.startswith("F") else 1.0),
                ("calf", -1.5),
            ):
                indices.append(dog.get_joint(f"{leg}_{key}_joint").dofs_idx_local[0])
                angles.append(angle)
        dog.set_dofs_position(angles, indices)
        foot = dog.get_link("FL_foot")
        guard = dog.get_link("FL_calflower1")
        for link in (foot, guard):
            print(link.name, "visuals", len(link.vgeoms), "collisions", len(link.geoms))
        assert len(foot.vgeoms) + len(guard.vgeoms) == 1
        owner = foot if foot.vgeoms else guard
        origin = foot.get_pos().cpu().numpy()
        visual = owner.vgeoms[0].get_pos().cpu().numpy()
        print("Foot frame (m):", origin)
        print("Collision center (m):", foot.geoms[0].get_pos().cpu().numpy())
        print(f"Visual origin to foot frame: {1000 * np.linalg.norm(visual - origin):.3f} mm")
        center = origin + (0, 0, 0.025)
        camera.set_pose(pos=center + (0.045, 0.32, 0.01), lookat=center)
        rgb, *_ = camera.render()
        Image.fromarray(rgb).save(output)
    finally:
        scene.destroy()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", default="urdf/go2/urdf/go2.urdf", help="Genesis Go2 URDF with ../dae meshes")
    parser.add_argument("--stock", action="store_true", help="Keep the original joint order")
    parser.add_argument("--out", type=Path, default=Path("forefoot.png"))
    args = parser.parse_args()
    gs.init(backend=gs.cpu, precision="64", logging_level="warning")
    try:
        source = Path(gs.morphs.URDF(file=args.source).file)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "urdf" / "go2.urdf"
            path.parent.mkdir()
            shutil.copytree(source.parent.parent / "dae", Path(tmp) / "dae")
            tree = ET.parse(source)
            if not args.stock:
                root = tree.getroot()
                joints = ("FL_calflower_joint", "FL_foot_joint")
                i, j = [list(root).index(root.find(f"joint[@name='{name}']")) for name in joints]
                root[i], root[j] = root[j], root[i]
            tree.write(path, encoding="utf-8", xml_declaration=True)
            compare(path, args.out)
    finally:
        gs.destroy()
