import trimesh
import os

def convert_ply_to_dae(ply_path, dae_path):
    print(f"Loading PLY from: {ply_path}")
    try:
        mesh = trimesh.load(ply_path)
        print(f"Mesh loaded. Vertices: {len(mesh.vertices)}, Faces: {len(mesh.faces)}")
        
        print(f"Exporting to DAE: {dae_path}")
        mesh.export(dae_path)
        print("Export successful.")
    except Exception as e:
        print(f"Error converting mesh: {e}")

if __name__ == "__main__":
    script_dir = os.path.dirname(os.path.abspath(__file__))
    ply_filename = 'uneven_terrain.ply'
    dae_filename = 'uneven_terrain.dae'
    
    ply_path = os.path.join(script_dir, ply_filename)
    dae_path = os.path.join(script_dir, dae_filename)
    
    convert_ply_to_dae(ply_path, dae_path)
