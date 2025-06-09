# 6D Pose Estimation from RGB-D Using Point Clouds & ICP

This project implements an end-to-end 6D pose estimation pipeline using classical geometry techniques. It consists of two main components:
1.  **Python Pipeline**: A prototyping environment using Open3D for RGB-D loading, point cloud generation, preprocessing, and initial alignment.
2.  **C++ ICP Module**: A high-performance module using the Open3D C++ API to perform the final registration (ICP) on exported point clouds.

## Results Summary

### Synthetic Test Case
The pipeline was verified using a synthetic test where the model is transformed by a known amount (approx 30° rotation, 5cm translation) and **Gaussian noise (std=1mm)** is added to simulate sensor noise.

**Goal**: Recover the known ground-truth transformation via ICP.

**Performance**:
-   **Fitness**: 1.0 (Perfect overlap)
-   **RMSE**: ~0.0017
-   **Rotation Error**: ~0.05°
-   **Translation Error**: ~0.08 mm

**Python vs C++ Equivalence**:
The C++ module produces **identical metrics** to the Python prototype, confirming it is a high-performance drop-in replacement suitable for robotics middleware:
-   **RMSE**: Identical (to 6 decimal places).
-   **Fitness**: Identical.
-   **Transform**: Identical (within floating point tolerance).

## Project Structure

```
.
├── cpp/                # C++ ICP module
│   ├── CMakeLists.txt  # Build configuration
│   └── icp.cpp         # C++ source code
├── data/               # Data directory
│   ├── color/          # RGB images
│   ├── depth/          # Depth images
│   ├── generated/      # Intermediate point clouds (debug)
│   ├── exported/       # Point clouds exported for C++ module
│   └── ...
├── python/             # Python pipeline
│   └── pipeline.py     # Main Python script
├── download_data.py    # Helper script to download sample data
└── README.md           # This file
```

## Prerequisites

-   **Python**: 3.8 - 3.11 (Open3D compatibility)
-   **C++ Compiler**: Clang (recommended) or GCC
-   **Libraries**: Open3D, NumPy

## Setup

1.  **Python Environment**:
    ```bash
    python3 -m venv venv
    source venv/bin/activate
    pip install open3d numpy
    ```

2.  **Download Data**:
    ```bash
    python download_data.py
    ```

3.  **Build C++ Module**:
    ```bash
    mkdir -p cpp/build
    cd cpp/build
    cmake ..
    make
    ```

## Usage

### 1. Run Python Pipeline
This script runs a **Synthetic Test Case** by default, which:
1.  Loads the bunny model.
2.  Applies a known ground-truth transformation to create a "synthetic scene".
3.  Runs ICP to recover the transformation.
4.  Calculates rotation (degrees) and translation (mm) errors.
5.  Exports the data for the C++ module.

```bash
python python/pipeline.py
```

Output:
-   **Accuracy**: Fitness ≈ 1.0, Rotation Error < 0.1°, Translation Error < 0.1 mm.
-   `SUCCESS: Synthetic test passed!`
-   Exported point clouds in `data/exported/`.
-   Screenshots saved to `data/screenshots/` (if display available).

### 2. Run C++ ICP Module
This executable loads the exported point clouds and performs fine registration using ICP.

```bash
# Ensure exported data is in the build directory
cp data/exported/*.ply cpp/build/
cd cpp/build
./icp_cpp
```

Output:
-   Transformation matrix printed to stdout (matches Python result).
-   `model_aligned_cpp.ply`: The aligned model point cloud.

## Implementation Details

### Python Pipeline
-   **Synthetic Test**: Proves the algorithm works by aligning a model to a transformed version of itself.
-   **RGB-D Loading**: Reads color and depth images, combines them using camera intrinsics.
-   **Point Cloud Generation**: Back-projects pixels to 3D space.
-   **Preprocessing**: Voxel downsampling (5cm) to reduce noise and computation.
-   **Initial Alignment**: Computes centroids of scene and model to calculate a rough translation.
-   **Export**: Saves `scene.ply` and `model.ply` for the C++ module.

### C++ Module
-   **Loading**: Reads the preprocessed `.ply` files.
-   **Alignment**: Re-calculates centroid alignment (or uses provided initial guess).
-   **ICP**: Runs Point-to-Point ICP to minimize the distance between the model and the scene.
-   **Output**: Prints the final 4x4 transformation matrix.

## Limitations
-   **Real-World Data Mismatch**: When tested on the sample RGB-D scenes (Redwood dataset), the bunny model does not correspond to any object in the room. Consequently, ICP does not converge to a meaningful location. This is an expected behavior of geometry-based registration without semantic segmentation.
-   **Initial Guess**: Relies on centroid alignment, which assumes the object is isolated. Complex scenes require 3D object detection or manual initialization.
