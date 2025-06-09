#include <open3d/Open3D.h>
#include <iostream>
#include <memory>
#include <Eigen/Dense>

using namespace open3d;

void PrintTransformation(const Eigen::Matrix4d& transformation) {
    std::cout << "Transformation:" << std::endl;
    std::cout << transformation << std::endl;
}

int main(int argc, char* argv[]) {
    // Set Open3D log level
    utility::SetVerbosityLevel(utility::VerbosityLevel::Error);

    std::string scene_path = "scene.ply";
    std::string model_path = "model.ply";

    if (argc > 1) scene_path = argv[1];
    if (argc > 2) model_path = argv[2];

    std::cout << "Loading scene from " << scene_path << std::endl;
    auto scene = io::CreatePointCloudFromFile(scene_path);
    if (scene == nullptr) {
        std::cerr << "Failed to load scene point cloud." << std::endl;
        return -1;
    }

    std::cout << "Loading model from " << model_path << std::endl;
    auto model = io::CreatePointCloudFromFile(model_path);
    if (model == nullptr) {
        std::cerr << "Failed to load model point cloud." << std::endl;
        return -1;
    }

    std::cout << "Scene points: " << scene->points_.size() << std::endl;
    std::cout << "Model points: " << model->points_.size() << std::endl;

    // Initial Alignment (Centroid)
    Eigen::Vector3d scene_center = scene->GetCenter();
    Eigen::Vector3d model_center = model->GetCenter();
    Eigen::Vector3d translation = scene_center - model_center;

    Eigen::Matrix4d init_transform = Eigen::Matrix4d::Identity();
    init_transform.block<3, 1>(0, 3) = translation;

    std::cout << "Initial Alignment Translation: " << translation.transpose() << std::endl;

    // ICP Configuration
    double threshold = 0.02; // 2cm
    int max_iteration = 2000;

    std::cout << "Running ICP..." << std::endl;
    auto result = pipelines::registration::RegistrationICP(
        *model, *scene, threshold, init_transform,
        pipelines::registration::TransformationEstimationPointToPoint(),
        pipelines::registration::ICPConvergenceCriteria(1e-6, 1e-6, max_iteration)
    );

    std::cout << "ICP Fitness: " << result.fitness_ << std::endl;
    std::cout << "ICP RMSE: " << result.inlier_rmse_ << std::endl;
    PrintTransformation(result.transformation_);

    // Save aligned model for verification
    auto model_aligned = std::make_shared<geometry::PointCloud>(*model);
    model_aligned->Transform(result.transformation_);
    io::WritePointCloud("model_aligned_cpp.ply", *model_aligned);
    std::cout << "Saved aligned model to model_aligned_cpp.ply" << std::endl;

    return 0;
}
