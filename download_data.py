import open3d as o3d
import os
import shutil

def download_data():
    # Create data directory if it doesn't exist
    if not os.path.exists('data'):
        os.makedirs('data')

    print("Downloading SampleRedwoodRGBDImages...")
    redwood_rgbd = o3d.data.SampleRedwoodRGBDImages()
    print(f"Downloaded to {redwood_rgbd.data_root}")
    
    # Copy files to our data directory
    # The dataset contains color/ and depth/ folders
    source_color = os.path.join(redwood_rgbd.data_root, "color")
    source_depth = os.path.join(redwood_rgbd.data_root, "depth")
    
    if os.path.exists(source_color):
        if os.path.exists('data/color'):
            shutil.rmtree('data/color')
        shutil.copytree(source_color, 'data/color')
        print("Copied color images to data/color")
        
    if os.path.exists(source_depth):
        if os.path.exists('data/depth'):
            shutil.rmtree('data/depth')
        shutil.copytree(source_depth, 'data/depth')
        print("Copied depth images to data/depth")

    print("Downloading BunnyMesh...")
    bunny = o3d.data.BunnyMesh()
    print(f"Downloaded to {bunny.path}")
    
    shutil.copy(bunny.path, 'data/bunny.ply')
    print("Copied bunny.ply to data/bunny.ply")

    # Create a simple cube as a fallback/alternative
    print("Creating simple cube...")
    cube = o3d.geometry.TriangleMesh.create_box(width=0.1, height=0.1, depth=0.1)
    cube.compute_vertex_normals()
    o3d.io.write_triangle_mesh("data/cube.ply", cube)
    print("Created data/cube.ply")

if __name__ == "__main__":
    download_data()
