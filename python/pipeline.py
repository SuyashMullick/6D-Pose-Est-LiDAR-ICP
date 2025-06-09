import open3d as o3d
import numpy as np
import os
import glob

def load_intrinsics(path="data/camera_primesense.json"):
    """
    Load camera intrinsics from a JSON file.
    """
    if os.path.exists(path):
        intrinsics = o3d.io.read_pinhole_camera_intrinsic(path)
        print(f"Loaded intrinsics from {path}")
        return intrinsics
    else:
        print(f"Warning: Intrinsics file {path} not found. Using PinholeCameraIntrinsicParameters.PrimeSenseDefault")
        return o3d.camera.PinholeCameraIntrinsic(
            o3d.camera.PinholeCameraIntrinsicParameters.PrimeSenseDefault)

def load_rgbd(color_dir="data/color", depth_dir="data/depth", frame_idx=0):
    """
    Load a single RGB-D frame (color + depth images).
    """
    color_files = sorted(glob.glob(os.path.join(color_dir, "*.jpg")))
    depth_files = sorted(glob.glob(os.path.join(depth_dir, "*.png")))

    if not color_files or not depth_files:
        raise FileNotFoundError("Color or depth images not found in data directories.")

    if frame_idx >= len(color_files) or frame_idx >= len(depth_files):
        raise IndexError(f"Frame index {frame_idx} out of range.")

    color_path = color_files[frame_idx]
    depth_path = depth_files[frame_idx]

    print(f"Loading RGB: {color_path}")
    print(f"Loading Depth: {depth_path}")

    color = o3d.io.read_image(color_path)
    depth = o3d.io.read_image(depth_path)

    # Create RGBDImage
    # depth_scale=1000.0 is standard for many datasets (1 unit = 1mm), but Redwood might be different.
    # Open3D default is 1000.0, depth_trunc=3.0
    rgbd_image = o3d.geometry.RGBDImage.create_from_color_and_depth(
        color, depth, depth_scale=1000.0, depth_trunc=3.0, convert_rgb_to_intensity=False)

    return rgbd_image

def create_point_cloud(rgbd_image, intrinsic):
    """
    Convert RGBDImage to PointCloud.
    """
    pcd = o3d.geometry.PointCloud.create_from_rgbd_image(
        rgbd_image, intrinsic)
    # Flip it, otherwise the pointcloud will be upside down
    pcd.transform([[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1]])
    return pcd

def preprocess_point_cloud(pcd, voxel_size=0.05):
    """
    Preprocess the point cloud: downsampling and outlier removal.
    """
    print(f"Original points: {len(pcd.points)}")
    
    # Voxel downsampling
    pcd_down = pcd.voxel_down_sample(voxel_size)
    print(f"Downsampled points: {len(pcd_down.points)}")
    
    # Estimate normals (useful for ICP)
    pcd_down.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_size * 2, max_nn=30))
    
    # Outlier removal (optional but recommended)
    # cl, ind = pcd_down.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)
    # pcd_down = pcd_down.select_by_index(ind)
    # print(f"After outlier removal: {len(pcd_down.points)}")
    
    return pcd_down

def prepare_model(model_path="data/bunny.ply", voxel_size=0.05):
    """
    Load CAD model, convert to point cloud, and downsample.
    """
    if not os.path.exists(model_path):
        print(f"Warning: Model {model_path} not found. Using fallback cube.")
        model_path = "data/cube.ply"
        
    print(f"Loading model from {model_path}")
    mesh = o3d.io.read_triangle_mesh(model_path)
    
    # Sample points from mesh to create a dense point cloud
    # 100,000 points is usually enough for a good representation
    pcd = mesh.sample_points_uniformly(number_of_points=100000)
    
    print(f"Model original points: {len(pcd.points)}")
    
    # Preprocess (downsample)
    pcd_down = preprocess_point_cloud(pcd, voxel_size)
    
    return pcd_down

def initial_alignment(source, target):
    """
    Perform initial alignment by matching centroids.
    Returns the transformation matrix.
    """
    print("Computing centroids...")
    source_center = source.get_center()
    target_center = target.get_center()
    
    print(f"Source center: {source_center}")
    print(f"Target center: {target_center}")
    
    # Translation vector
    translation = target_center - source_center
    
    # Construct 4x4 transformation matrix
    transformation = np.identity(4)
    transformation[:3, 3] = translation
    
    return transformation

def run_icp(source, target, init_transform, threshold=0.02):
    """
    Run ICP registration.
    """
    print("Running ICP...")
    
    # Point-to-point ICP
    reg_p2p = o3d.pipelines.registration.registration_icp(
        source, target, threshold, init_transform,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=2000)
    )
    
    print(f"ICP Fitness: {reg_p2p.fitness}")
    print(f"ICP RMSE: {reg_p2p.inlier_rmse}")
    print("Transformation:\n", reg_p2p.transformation)
    
    return reg_p2p.transformation, reg_p2p.fitness, reg_p2p.inlier_rmse

def export_for_cpp(scene, model, output_dir="data/exported"):
    """
    Export point clouds for C++ module.
    """
    if not os.path.exists(output_dir):
        os.makedirs(output_dir)
        
    scene_path = os.path.join(output_dir, "scene.ply")
    model_path = os.path.join(output_dir, "model.ply")
    
    print(f"Exporting scene to {scene_path}")
    o3d.io.write_point_cloud(scene_path, scene)
    
    print(f"Exporting model to {model_path}")
    o3d.io.write_point_cloud(model_path, model)

def calculate_errors(T_true, T_est):
    """
    Calculate rotation error (degrees) and translation error (mm).
    """
    R_true = T_true[:3, :3]
    t_true = T_true[:3, 3]
    R_est = T_est[:3, :3]
    t_est = T_est[:3, 3]
    
    # Translation error (L2 norm)
    t_err = np.linalg.norm(t_true - t_est) * 1000.0 # Convert to mm
    
    # Rotation error (Geodesic distance on SO(3))
    # trace(R_true * R_est^T) = 1 + 2cos(theta)
    R_diff = R_true @ R_est.T
    tr = np.trace(R_diff)
    cos_theta = (tr - 1.0) / 2.0
    cos_theta = np.clip(cos_theta, -1.0, 1.0) # Numerical stability
    r_err_rad = np.arccos(cos_theta)
    r_err_deg = np.degrees(r_err_rad)
    
    return r_err_deg, t_err

def capture_screenshot(geometries, filename, width=1920, height=1080):
    """
    Capture screenshot of geometries safely.
    """
    if os.environ.get("HEADLESS") or os.environ.get("DISPLAY") is None:
        print(f"Skipping screenshot {filename} (headless environment)")
        return

    try:
        vis = o3d.visualization.Visualizer()
        vis.create_window(visible=False, width=width, height=height)
        
        for geom in geometries:
            vis.add_geometry(geom)
            
        vis.poll_events()
        vis.update_renderer()
        vis.capture_screen_image(filename)
        vis.destroy_window()
        print(f"Saved screenshot to {filename}")
    except Exception as e:
        print(f"Could not capture screenshot (headless?): {e}")

def run_synthetic_test():
    """
    Run a synthetic test case with known ground truth.
    """
    print("\n=== Running Synthetic Test Case ===")
    
    # Load model with higher resolution
    model = prepare_model("data/bunny.ply", voxel_size=0.005)
    model.paint_uniform_color([1, 0.706, 0]) # Yellowish bunny
    print(f"Model points: {len(model.points)}")
    
    # Create synthetic scene by applying known transform
    T_true = np.identity(4)
    # Rotation (approx 30 deg around Z)
    R = o3d.geometry.get_rotation_matrix_from_xyz((0, 0, np.pi/6))
    T_true[:3, :3] = R
    T_true[:3, 3] = [0.05, 0.05, 0.0] # Translation
    
    print("True Transform:\n", T_true)
    
    scene = copy.deepcopy(model)
    scene.transform(T_true)
    scene.paint_uniform_color([0, 0.651, 0.929]) # Blueish scene
    
    # Add some noise
    noise = np.random.normal(0, 0.001, size=np.asarray(scene.points).shape)
    scene.points = o3d.utility.Vector3dVector(np.asarray(scene.points) + noise)
    
    # Initial Alignment (Identity)
    init_transform = np.identity(4)
    
    # Screenshot: Before ICP
    if not os.path.exists("data/screenshots"):
        os.makedirs("data/screenshots")
    capture_screenshot([scene, model], "data/screenshots/01_synthetic_before_icp.png")
    
    # Run ICP
    final_transform, fitness, rmse = run_icp(model, scene, init_transform, threshold=0.02)
    
    print("Estimated Transform:\n", final_transform)
    
    # Calculate errors
    r_err, t_err = calculate_errors(T_true, final_transform)
    print(f"\nRotation Error: {r_err:.4f} degrees")
    print(f"Translation Error: {t_err:.4f} mm")
    
    # Verify
    if fitness > 0.9 and r_err < 1.0 and t_err < 2.0:
        print("SUCCESS: Synthetic test passed!")
    else:
        print("WARNING: Synthetic test results suboptimal.")
        
    # Export for C++
    export_for_cpp(scene, model)
    
    # Save visuals
    model_aligned = copy.deepcopy(model)
    model_aligned.transform(final_transform)
    model_aligned.paint_uniform_color([1, 0.0, 0.0]) # Red aligned model (should overlap blue)
    
    # Screenshot: After Python ICP
    capture_screenshot([scene, model_aligned], "data/screenshots/02_synthetic_after_python_icp.png")
    
    # Check for C++ result and visualize if available
    cpp_model_path = "cpp/build/model_aligned_cpp.ply"
    if os.path.exists(cpp_model_path):
        print("\nFound C++ output, visualizing...")
        model_cpp = o3d.io.read_point_cloud(cpp_model_path)
        model_cpp.paint_uniform_color([0, 1, 0]) # Green C++ result
        capture_screenshot([scene, model_cpp], "data/screenshots/03_synthetic_after_cpp_icp.png")

def main():
    # Test loading
    intrinsics = load_intrinsics()
    
    # --- Synthetic Test ---
    run_synthetic_test()
    
    # --- Real Data Test (Optional) ---
    # print("\n=== Running Real Data Test ===")
    # try:
    #     rgbd = load_rgbd(frame_idx=0)
    #     pcd = create_point_cloud(rgbd, intrinsics)
        
    #     # Preprocessing
    #     voxel_size = 0.05 
    #     pcd_down = preprocess_point_cloud(pcd, voxel_size=voxel_size)
        
    #     # Model Preparation (keep more points)
    #     model_down = prepare_model(model_path="data/bunny.ply", voxel_size=0.01)
        
    #     # Initial Alignment
    #     init_transform = initial_alignment(model_down, pcd_down)
        
    #     # ICP
    #     final_transform, fitness, rmse = run_icp(model_down, pcd_down, init_transform)
        
    #     # Save
    #     model_aligned = copy.deepcopy(model_down)
    #     model_aligned.transform(final_transform)
    #     o3d.io.write_point_cloud("data/generated/scene_down.ply", pcd_down)
    #     o3d.io.write_point_cloud("data/generated/model_aligned_real.ply", model_aligned)
        
    # except Exception as e:
    #     print(f"Error in real data test: {e}")

if __name__ == "__main__":
    import copy
    main()
