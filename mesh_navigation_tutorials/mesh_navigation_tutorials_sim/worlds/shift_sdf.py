
import xml.etree.ElementTree as ET
import sys
import numpy as np

def parse_pose(pose_str):
    return [float(x) for x in pose_str.split()]

def format_pose(nums):
    return " ".join(f"{x:.6f}" for x in nums)

def shift_sdf(input_file, output_file, z_shift):
    tree = ET.parse(input_file)
    root = tree.getroot()
    
    world = root.find('world')
    if world is None:
        print("No world found")
        return

    for model in world.findall('model'):
        name = model.get('name')
        # Skip ground plane if present, or shift it too? 
        # Usually ground plane is at 0. If we shift everything else down, ground plane might clip?
        # The user wanted ground plane removed from map.
        # But for physics, we might want it at -0.34? Or keep it at 0?
        # If we shift terrain down, the old "ground" (at 0) is now at -0.34.
        # The NEW ground should be at 0.
        # But the robot stands on the platform (now at 0).
        # So the "ground plane" should be lowered or removed.
        
        pose_elem = model.find('pose')
        if pose_elem is not None:
            pose = parse_pose(pose_elem.text)
            pose[2] += z_shift
            pose_elem.text = format_pose(pose)
            print(f"Shifted {name} to Z={pose[2]}")
        else:
            # If no pose, it's at 0. Shift it.
            pose = [0,0, z_shift, 0,0,0]
            new_pose = ET.SubElement(model, 'pose')
            new_pose.text = format_pose(pose)
            print(f"Shifted {name} to Z={pose[2]} (new pose)")

    tree.write(output_file)
    print(f"Saved shifted SDF to {output_file}")

if __name__ == "__main__":
    # Shift by -0.34 (Platform top 0.29 + 0.05 = 0.34)
    # Target: Top at 0.
    shift_sdf('uneven_terrain.sdf', 'uneven_terrain_original.sdf', +0.34)
