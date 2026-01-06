import xml.etree.ElementTree as ET
import trimesh
import numpy as np
from scipy.spatial.transform import Rotation as R
import subprocess
import os


def parse_pose(pose_str):
    """Converts Gazebo pose string 'x y z roll pitch yaw' to a 4x4 matrix."""
    vals = [float(x) for x in pose_str.split()]
    translation = vals[:3]
    rotation = vals[3:]

    mat = np.eye(4)
    r = R.from_euler('xyz', rotation).as_matrix()
    mat[:3, :3] = r
    mat[:3, 3] = translation
    return mat


def create_mesh_from_sdf(file_path):
    tree = ET.parse(file_path)
    root = tree.getroot()
    world = root.find('world')

    meshes = []

    for model in world.findall('model'):
        model_name = model.get('name')

        if model_name == 'ground_plane':
            continue

        model_pose_str = model.find('pose').text if model.find('pose') is not None else "0 0 0 0 0 0"
        model_matrix = parse_pose(model_pose_str)

        for link in model.findall('link'):
            link_pose_str = link.find('pose').text if link.find('pose') is not None else "0 0 0 0 0 0"
            link_matrix = parse_pose(link_pose_str)

            for visual in link.findall('visual'):
                visual_pose_str = visual.find('pose').text if visual.find('pose') is not None else "0 0 0 0 0 0"
                visual_matrix = parse_pose(visual_pose_str)

                combined_matrix = model_matrix @ link_matrix @ visual_matrix

                geom = visual.find('geometry')
                if geom is None:
                    continue

                mesh_obj = None

                box = geom.find('box')
                if box is not None:
                    size = [float(x) for x in box.find('size').text.split()]
                    mesh_obj = trimesh.creation.box(extents=size)

                sphere = geom.find('sphere')
                if sphere is not None:
                    radius = float(sphere.find('radius').text)
                    mesh_obj = trimesh.creation.uv_sphere(radius=radius)

                cylinder = geom.find('cylinder')
                if cylinder is not None:
                    radius = float(cylinder.find('radius').text)
                    length = float(cylinder.find('length').text)
                    mesh_obj = trimesh.creation.cylinder(radius=radius, height=length)

                if mesh_obj is not None:
                    mesh_obj.apply_transform(combined_matrix)
                    meshes.append(mesh_obj)

    combined_mesh = trimesh.util.concatenate(meshes)
    return combined_mesh


# ---- Execute conversion ----

ply_file = "uneven_terrain.ply"
dae_file = "uneven_terrain.dae"

full_mesh = create_mesh_from_sdf("uneven_terrain.sdf")
full_mesh.export(ply_file)

# Run ctmconv: input.ply -> output.dae
subprocess.run(
    ["ctmconv", ply_file, dae_file],
    check=True
)

print("Mesh exported successfully:")
print(f"  PLY : {ply_file}")
print(f"  DAE : {dae_file}")
