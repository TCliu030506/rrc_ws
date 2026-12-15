#include "../include/pointcloud_planner/pcl_cloudslam.h"
#include "../include/pointcloud_planner/concave_path_planning.h"
#include "../include/pointcloud_planner/concave_roi_refinement.h"
#include "../include/pointcloud_planner/concave_workpiece_frame.h"
#include "../include/pointcloud_planner/camera_distance_filter.h"
#include "../include/pointcloud_planner/premodel_surface_utils.h"
#include "../include/pointcloud_planner/roi_mode_utils.h"
#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#ifdef HAVE_MECHEYE
#include <mecheye_ros_interface/srv/capture_point_cloud.hpp>
#endif
#include <X11/Xlib.h>
#ifdef Success
#undef Success
#endif
#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <sstream>
using json = nlohmann::json;
using pointcloudslam_cpp::extract_corner_candidates_xy;
using pointcloudslam_cpp::filter_by_normal_dot;
using pointcloudslam_cpp::filter_by_platform_height;
using pointcloudslam_cpp::fit_plane_ransac;
using pointcloudslam_cpp::keep_largest_cluster;
using pointcloudslam_cpp::orient_plane_toward_workpiece;
using pointcloudslam_cpp::PointCloudXYZ;
using pointcloudslam_cpp::PlaneFitResult;
using pointcloudslam_cpp::ConcavePathParams;
using pointcloudslam_cpp::ConcavePathResult;
using pointcloudslam_cpp::generate_concave_path;
using pointcloudslam_cpp::fit_workpiece_frame;
using pointcloudslam_cpp::transform_cloud_to_workpiece;
using pointcloudslam_cpp::WorkpieceFrameParams;
using pointcloudslam_cpp::WorkpieceFrameResult;

#define BORDER_DIS 0.02

namespace {

Eigen::Vector3d project_to_tangent_plane(const Eigen::Vector3d &vector_in, const Eigen::Vector3d &normal)
{
    return vector_in - vector_in.dot(normal) * normal;
}

Eigen::Vector3d choose_fallback_tangent(const Eigen::Vector3d &normal)
{
    Eigen::Vector3d ref_x(1.0, 0.0, 0.0);
    Eigen::Vector3d tangent = project_to_tangent_plane(ref_x, normal);
    if (tangent.norm() < 1e-8) {
        Eigen::Vector3d ref_y(0.0, 1.0, 0.0);
        tangent = project_to_tangent_plane(ref_y, normal);
    }
    if (tangent.norm() < 1e-8) {
        tangent = Eigen::Vector3d::UnitX();
    }
    return tangent.normalized();
}

std::string shell_quote(const std::string &value)
{
    std::string quoted = "'";
    for (const char ch : value) {
        if (ch == '\'') {
            quoted += "'\\''";
        } else {
            quoted += ch;
        }
    }
    quoted += "'";
    return quoted;
}

PointCloudXYZ::Ptr build_premodel_cone_cloud(
    double base_diameter,
    double generatrix_angle_deg,
    double sample_spacing)
{
    PointCloudXYZ::Ptr cloud_model(new PointCloudXYZ);
    const double radius_max = 0.5 * base_diameter;
    if (radius_max <= 0.0 || generatrix_angle_deg < 0.0 || sample_spacing <= 0.0) {
        return cloud_model;
    }

    const double angle_rad = generatrix_angle_deg * M_PI / 180.0;
    const double slope = std::tan(angle_rad);
    const double radial_step = std::max(0.5 * sample_spacing, 0.001);
    for (double rho = radial_step; rho <= radius_max + 1e-9; rho += radial_step) {
        const int phi_count = std::max(
            16,
            static_cast<int>(std::ceil(2.0 * M_PI * rho / sample_spacing))
        );
        for (int i = 0; i < phi_count; ++i) {
            const double phi = 2.0 * M_PI * static_cast<double>(i) /
                static_cast<double>(phi_count);
            pcl::PointXYZ point;
            point.x = static_cast<float>(rho * std::cos(phi));
            point.y = static_cast<float>(rho * std::sin(phi));
            point.z = static_cast<float>(rho * slope);
            cloud_model->points.push_back(point);
        }
    }
    cloud_model->width = static_cast<uint32_t>(cloud_model->points.size());
    cloud_model->height = 1;
    cloud_model->is_dense = false;
    return cloud_model;
}

Eigen::Vector3d rotation_matrix_to_rotvec_continuous(
    const Eigen::Matrix3d &rotation,
    bool has_previous_quaternion,
    const Eigen::Quaterniond &previous_quaternion,
    Eigen::Quaterniond *current_quaternion_out)
{
    Eigen::Quaterniond quaternion(rotation);
    quaternion.normalize();

    // q and -q represent the same rotation. Enforce sign continuity to avoid
    // discontinuous orientation representation in the exported path.
    if (has_previous_quaternion && quaternion.dot(previous_quaternion) < 0.0) {
        quaternion.coeffs() *= -1.0;
    }

    if (current_quaternion_out != nullptr) {
        *current_quaternion_out = quaternion;
    }

    Eigen::AngleAxisd aa(quaternion);
    if (!std::isfinite(aa.angle()) || aa.angle() < 1e-8) {
        return Eigen::Vector3d::Zero();
    }
    return aa.axis() * aa.angle();
}

Eigen::Matrix3d rpy_to_rotation_matrix(double rx, double ry, double rz)
{
    Eigen::AngleAxisd roll_angle(rx, Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd pitch_angle(ry, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd yaw_angle(rz, Eigen::Vector3d::UnitZ());
    Eigen::Quaterniond quaternion = yaw_angle * pitch_angle * roll_angle;
    return quaternion.toRotationMatrix();
}

bool save_matrix4d(const std::string &path, const Eigen::Matrix4d &matrix)
{
    std::ofstream file(path, std::ios::trunc);
    if (!file.is_open()) {
        return false;
    }

    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            file << matrix(row, col);
            if (col + 1 < 4) {
                file << " ";
            }
        }
        file << "\n";
    }
    return true;
}

bool load_matrix4d(const std::string &path, Eigen::Matrix4d *matrix)
{
    if (matrix == nullptr) {
        return false;
    }

    std::ifstream file(path);
    if (!file.is_open()) {
        return false;
    }

    Eigen::Matrix4d loaded = Eigen::Matrix4d::Identity();
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            if (!(file >> loaded(row, col))) {
                return false;
            }
        }
    }
    *matrix = loaded;
    return true;
}

bool load_json_matrix4d(
    const std::string &path,
    const std::string &key,
    Eigen::Matrix4d *matrix,
    std::string *error_message)
{
    if (matrix == nullptr) {
        if (error_message != nullptr) {
            *error_message = "output matrix is null";
        }
        return false;
    }

    std::ifstream file(path);
    if (!file.is_open()) {
        if (error_message != nullptr) {
            *error_message = "failed to open file";
        }
        return false;
    }

    json data;
    try {
        file >> data;
    } catch (const std::exception &e) {
        if (error_message != nullptr) {
            *error_message = std::string("failed to parse JSON: ") + e.what();
        }
        return false;
    }

    if (!data.contains(key) || !data[key].is_array() || data[key].size() != 4) {
        if (error_message != nullptr) {
            *error_message = "missing or invalid 4x4 matrix key: " + key;
        }
        return false;
    }

    Eigen::Matrix4d loaded = Eigen::Matrix4d::Identity();
    for (int row = 0; row < 4; ++row) {
        if (!data[key][row].is_array() || data[key][row].size() != 4) {
            if (error_message != nullptr) {
                *error_message = "matrix row is not length 4";
            }
            return false;
        }
        for (int col = 0; col < 4; ++col) {
            if (!data[key][row][col].is_number()) {
                if (error_message != nullptr) {
                    *error_message = "matrix element is not numeric";
                }
                return false;
            }
            loaded(row, col) = data[key][row][col].get<double>();
        }
    }

    *matrix = loaded;
    return true;
}

bool compute_cloud_bounds(
    const PointCloudXYZ::ConstPtr &cloud,
    Eigen::Vector3d *min_point,
    Eigen::Vector3d *max_point)
{
    if (!cloud || cloud->empty() || min_point == nullptr || max_point == nullptr) {
        return false;
    }

    *min_point = Eigen::Vector3d::Constant(std::numeric_limits<double>::max());
    *max_point = Eigen::Vector3d::Constant(std::numeric_limits<double>::lowest());
    for (const auto &point : cloud->points) {
        min_point->x() = std::min(min_point->x(), static_cast<double>(point.x));
        min_point->y() = std::min(min_point->y(), static_cast<double>(point.y));
        min_point->z() = std::min(min_point->z(), static_cast<double>(point.z));
        max_point->x() = std::max(max_point->x(), static_cast<double>(point.x));
        max_point->y() = std::max(max_point->y(), static_cast<double>(point.y));
        max_point->z() = std::max(max_point->z(), static_cast<double>(point.z));
    }
    return true;
}

}



pcl_cloudslam::pcl_cloudslam():rclcpp::Node("pcl_cloudslam_node")
{
    RCLCPP_INFO(this->get_logger(), "点云SLAM节点启动");
    const auto package_share_dir = std::filesystem::path(
        ament_index_cpp::get_package_share_directory("pointcloud_planner")
    );
    const bool v5 = declare_parameter<int>("asm_version", 4) == 5;
    const auto data_dir = std::filesystem::path(v5 ?
        declare_parameter<std::string>("v5_output_dir", "") : POINTCLOUD_PLANNER_SOURCE_DATA_DIR);
    if (v5 && !data_dir.is_absolute()) {
        throw std::invalid_argument("V5 requires an absolute planning output directory");
    }
    const auto path_planning_dir = data_dir / "path_planning";
    std::filesystem::create_directories(path_planning_dir);
    file_path = data_dir.string() + "/";
    plan_path = path_planning_dir.string() + "/";
    cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    is_record = true;
    is_areapicked = false;
    if (!v5) {
        pcl_sub = create_subscription<sensor_msgs::msg::PointCloud2>(
            "/camera/camera/depth/color/points", 10,
            std::bind(&pcl_cloudslam::pcl_callback, this, std::placeholders::_1));
    }
    // 创建 robotstate 订阅者
    robot_state_sub_ = this->create_subscription<ur5_msg::msg::RobotState>(
        "robotstate", 10, std::bind(&pcl_cloudslam::robot_state_callback, this, std::placeholders::_1));    // 创建 robotstate 订阅者

    declare_parameter<double>("Leafsize", 0.005);
    declare_parameter<double>("min_camera_distance_m", 0.30);
    declare_parameter<double>("max_camera_distance_m", 2.00);
    declare_parameter<double>("ArroundDistance", 0.01);
    declare_parameter<double>("x_step",0.0035);
    declare_parameter<double>("y_step",0.064);
    declare_parameter<double>("normal_smoothing_alpha", 0.2);
    declare_parameter<double>("tool_mount_rx", 3.141592653589793);
    declare_parameter<double>("tool_mount_ry", 0.0);
    declare_parameter<double>("tool_mount_rz", 0.0);
    declare_parameter<double>("tool_tip_x", 0.0);
    declare_parameter<double>("tool_tip_y", 0.0);
    // declare_parameter<double>("tool_tip_z", 0.21468);
    declare_parameter<double>("tool_tip_z", 0.0);
    declare_parameter<double>("surface_clearance", 0.005);
    declare_parameter<double>("max_dz_step", 0.003);
    declare_parameter<bool>("enable_turn_z_smoothing", true);
    declare_parameter<double>("turn_dy_threshold", 1e-4);
    declare_parameter<double>("probe_length_m", 0.18);
    declare_parameter<double>("probe_width_m", 0.075);
    declare_parameter<double>("probe_boundary_margin_m", 0.0);
    declare_parameter<std::string>("planning_mode", "plane");
    declare_parameter<double>("cylinder_view_distance_m", 0.35);
    declare_parameter<double>("platform_plane_threshold", 0.005);
    declare_parameter<double>("roi_height_min", 0.015);
    declare_parameter<double>("roi_height_max", 0.090);
    declare_parameter<int>("roi_normal_k", 40);
    declare_parameter<double>("roi_normal_dot_min", 0.55);
    declare_parameter<double>("roi_cluster_tolerance", 0.008);
    declare_parameter<int>("roi_min_cluster_size", 100);
    declare_parameter<int>("roi_max_cluster_size", 250000);
    declare_parameter<double>("corner_patch_ratio", 0.15);
    declare_parameter<int>("platform_candidate_min_points", 80);
    declare_parameter<double>("workpiece_center_percentile_low", 5.0);
    declare_parameter<double>("workpiece_center_percentile_high", 95.0);
    declare_parameter<double>("workpiece_normal_fit_radius", 0.03);
    declare_parameter<int>("workpiece_normal_fit_k", 100);
    declare_parameter<int>("workpiece_min_normal_fit_points", 50);
    declare_parameter<int>("workpiece_min_roi_points", 500);
    declare_parameter<double>("workpiece_axis_projection_min_norm", 0.1);
    declare_parameter<bool>("workpiece_use_platform_normal", true);
    declare_parameter<double>("concave_probe_radial_length", 0.030);
    declare_parameter<double>("concave_radial_step", 0.020);
    declare_parameter<double>("concave_boundary_margin", 0.003);
    declare_parameter<double>("concave_r_end", 0.008);
    declare_parameter<double>("concave_scan_point_spacing", 0.003);
    declare_parameter<double>("concave_delta_phi_min_deg", 0.5);
    declare_parameter<double>("concave_delta_phi_max_deg", 5.0);
    declare_parameter<double>("concave_r_fit", 0.012);
    declare_parameter<double>("concave_phi_fit_deg", 5.0);
    declare_parameter<int>("concave_min_fit_points", 10);
    declare_parameter<double>("concave_normal_fit_radius", 0.015);
    declare_parameter<int>("concave_min_normal_fit_points", 10);
    declare_parameter<double>("concave_normal_smoothing_alpha", 0.2);
    declare_parameter<double>("concave_feed_step", 0.003);
    declare_parameter<bool>("concave_enable_transition_points", true);
    declare_parameter<bool>("concave_enable_path_smoothing", true);
    declare_parameter<int>("concave_position_smoothing_window", 9);
    declare_parameter<int>("concave_position_smoothing_order", 2);
    declare_parameter<int>("concave_position_smoothing_passes", 2);
    declare_parameter<double>("concave_position_smoothing_max_deviation", 0.002);
    declare_parameter<int>("concave_normal_window", 11);
    declare_parameter<int>("concave_normal_smoothing_passes", 2);
    declare_parameter<bool>("concave_enable_quintic_transition", true);
    declare_parameter<std::string>("concave_tool_z_align", "negative_normal");
    declare_parameter<int>("concave_min_total_path_points", 20);
    declare_parameter<int>("concave_min_valid_points_per_layer", 8);
    declare_parameter<double>("premodel_cone_base_diameter", 0.45);
    declare_parameter<double>("premodel_cone_generatrix_angle_deg", 7.0);
    declare_parameter<double>("premodel_cone_sample_spacing", 0.002);
    declare_parameter<double>("function_premodel_sample_spacing", 0.0005);
    if (v5) {
        // Already depth optical -> flange in metres. No RealSense color correction.
        const auto values = declare_parameter("flange_T_camera", std::vector<double>{});
        if (values.size() != 16) {
            throw std::invalid_argument("Missing V5 flange_T_camera");
        }
        camera_to_end_effector = Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(
            values.data());
        const auto rotation = camera_to_end_effector.topLeftCorner<3, 3>();
        if (!camera_to_end_effector.allFinite() ||
            !camera_to_end_effector.row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1)) ||
            !rotation.isUnitary(1e-6) || std::abs(rotation.determinant() - 1) > 1e-6) {
            throw std::invalid_argument("Invalid V5 flange_T_camera");
        }
    } else {
        // 加载相机变换矩阵
        std::string camera_transform_path = file_path + "hand_eye_calibration.json";
        RCLCPP_INFO(this->get_logger(), "Loading camera transform from: %s", camera_transform_path.c_str());

        if (!load_camera_transform(camera_transform_path)) {
            RCLCPP_WARN(this->get_logger(), "Failed to load camera transform, using identity matrix");
            camera_to_end_effector = Eigen::Matrix4d::Identity();
        }
    }
    double tool_tip_x;
    double tool_tip_y;
    double tool_tip_z;
    get_parameter("tool_tip_x", tool_tip_x);
    get_parameter("tool_tip_y", tool_tip_y);
    get_parameter("tool_tip_z", tool_tip_z);
    probe_offset << tool_tip_x, tool_tip_y, tool_tip_z;
    RCLCPP_INFO(
        this->get_logger(),
        "Tool tip offset in TCP frame: [%.5f, %.5f, %.5f]",
        probe_offset(0), probe_offset(1), probe_offset(2)
    );
}


pcl_cloudslam::~pcl_cloudslam(){}

void pcl_cloudslam::pcl_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    if(is_record)
    {
        pcl::fromROSMsg(*msg, *cloud);
        double min_camera_distance_m;
        double max_camera_distance_m;
        get_parameter("min_camera_distance_m", min_camera_distance_m);
        get_parameter("max_camera_distance_m", max_camera_distance_m);
        cloud = pointcloudslam_cpp::filter_camera_distance_range(
            cloud,
            min_camera_distance_m,
            max_camera_distance_m
        );
        //pcl::io::savePCDFileASCII (file_path+"pcl_original.pcd", *cloud_update);
        //RCLCPP_INFO(this->get_logger(), "points_size(%d,%d)",msg->height,msg->width);
    }

}

bool pcl_cloudslam::capture_mecheye()
{
#ifndef HAVE_MECHEYE
    RCLCPP_ERROR(get_logger(), "Rebuild pointcloud_planner with the Mech-Eye ROS interface");
    return false;
#else
    using Capture = mecheye_ros_interface::srv::CapturePointCloud;
    using Cloud = sensor_msgs::msg::PointCloud2;
    using Clock = std::chrono::steady_clock;
    using namespace std::chrono_literals;

    // The camera may publish before its service response reaches us.
    Cloud::SharedPtr frame;
    auto sub = create_subscription<Cloud>("/camera/camera/depth/color/points", 1,
        [&frame](Cloud::SharedPtr msg) { frame = std::move(msg); });
    auto client = create_client<Capture>("/capture_point_cloud");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(get_node_base_interface());
    // Compare all observed states, including motion that returns to the starting pose.
    ur5_msg::msg::RobotState::SharedPtr before;
    bool moved = false;
    auto deadline = Clock::now() + 15s;
    auto wait_for = [&](auto ready) {
        while (rclcpp::ok() && Clock::now() < deadline) {
            if (before) {
                const auto state = get_latest_robot_state();
                for (size_t i = 0; i < 6; ++i) {
                    if (!std::isfinite(state->carte_pos[i]) ||
                        !(std::abs(state->joint_vel[i]) < 0.001) ||
                        !(std::abs(state->joint_pos[i] - before->joint_pos[i]) < 0.001)) {
                        moved = true;
                    }
                }
            }
            if (ready()) return true;
            executor.spin_once(20ms);
        }
        return false;
    };
    if (!wait_for([&] { return client->service_is_ready() && sub->get_publisher_count() == 1
                            && get_latest_robot_state(); })) {
        RCLCPP_ERROR(get_logger(), "Waiting for Mech-Eye service, cloud publisher or robotstate timed out");
        return false;
    }

    // robotstate has no exposure stamp. Only use stationary observations.
    before = get_latest_robot_state();
    if (!std::all_of(before->joint_vel.begin(), before->joint_vel.end(),
                     [](double v) { return std::abs(v) < 0.001; })) {
        RCLCPP_ERROR(get_logger(), "Need a stationary robot before Mech-Eye capture");
        return false;
    }
    frame.reset();
    deadline = Clock::now() + 15s;
    auto future = client->async_send_request(std::make_shared<Capture::Request>());
    if (!wait_for([&] { return future.wait_for(0s) == std::future_status::ready; })) {
        RCLCPP_ERROR(get_logger(), "Mech-Eye capture timed out");
        return false;
    }
    const auto reply = future.get();
    if (reply->error_code != 0 || reply->cloud_frame_id != "mechmind_camera/point_cloud" ||
        reply->cloud_stamp_sec <= 0) {
        RCLCPP_ERROR(get_logger(), "Mech-Eye capture failed: %s", reply->error_description.c_str());
        return false;
    }
    const auto at_reply = get_latest_robot_state();
    if (!wait_for([&] {
            return frame && frame->header.frame_id == reply->cloud_frame_id &&
                frame->header.stamp.sec == reply->cloud_stamp_sec &&
                frame->header.stamp.nanosec == reply->cloud_stamp_nanosec &&
                get_latest_robot_state() != at_reply;
        })) {
        RCLCPP_ERROR(get_logger(), "No matching Mech-Eye cloud or post-capture robotstate");
        return false;
    }
    if (moved) {
        RCLCPP_ERROR(get_logger(), "Robot pose changed during Mech-Eye capture");
        return false;
    }
    if (frame->data.empty() || frame->data.size() != size_t(frame->row_step) * frame->height ||
        frame->row_step != size_t(frame->width) * frame->point_step || frame->is_bigendian) {
        RCLCPP_ERROR(get_logger(), "Invalid Mech-Eye cloud layout");
        return false;
    }
    for (const char *axis : {"x", "y", "z"}) {
        const auto field = std::find_if(frame->fields.begin(), frame->fields.end(),
            [axis](const auto &f) { return f.name == axis; });
        if (field == frame->fields.end() || field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
            field->count != 1 || size_t(field->offset) + sizeof(float) > frame->point_step) {
            RCLCPP_ERROR(get_logger(), "Missing or invalid Mech-Eye XYZ field: %s", axis);
            return false;
        }
    }
    pcl_callback(frame);
    RCLCPP_INFO(get_logger(), "Mech-Eye capture: %zu valid points", cloud->size());
    return !cloud->empty();
#endif
}

bool pcl_cloudslam::pcl_filter()
{
    // save original pointcloud
    is_record=false;
    //
    pcl::io::savePCDFileASCII (file_path+"pcl_original.pcd", *cloud);

    // read saved pointcloud
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_original(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::io::loadPCDFile(file_path+"pcl_original.pcd",*cloud_original);
    std::cout << "PointCloud before filtering has: " << cloud_original->points.size() << " data points." << std::endl; //*
    //filter
    float leaf;
    get_parameter("Leafsize",leaf);
    RCLCPP_INFO(get_logger(),"Leafsize: %lf", leaf);
    pcl::VoxelGrid<pcl::PointXYZ> vg;
	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
	vg.setInputCloud(cloud_original);
	vg.setLeafSize(leaf, leaf, leaf);
    // PCL returns the unfiltered input on int32 index overflow. Split only large
    // V5 clouds at whole Z voxel boundaries, preserving the global grid and leaf size.
    std::vector<pcl::IndicesPtr> slabs;
    if (get_parameter("asm_version").as_int() == 5) {
        if (cloud_original->empty() || !(leaf > 0)) return false;
        Eigen::Vector4f lo, hi;
        pcl::getMinMax3D(*cloud_original, lo, hi);
        const float scale = 1.0f / leaf;
        const auto cell = [scale](float value) { return int64_t(std::floor(value * scale)); };
        const int64_t nx = cell(hi.x()) - cell(lo.x()) + 1;
        const int64_t ny = cell(hi.y()) - cell(lo.y()) + 1;
        const int64_t nz = cell(hi.z()) - cell(lo.z()) + 1;
        const int64_t layers = std::numeric_limits<int32_t>::max() / nx / ny;
        if (layers < 1) return false;
        if (nz > layers) {
            for (int64_t z = 0; z < nz; z += layers) {
                slabs.push_back(std::make_shared<pcl::Indices>());
            }
            for (size_t i = 0; i < cloud_original->size(); ++i) {
                const auto z = cell((*cloud_original)[i].z) - cell(lo.z());
                slabs[z / layers]->push_back(i);
            }
        }
    }
    if (slabs.empty()) {
        vg.filter(*cloud_filtered);
    } else {
        for (const auto &indices : slabs) {
            if (indices->empty()) continue;
            vg.setIndices(indices);
            PointCloudXYZ part;
            vg.filter(part);
            *cloud_filtered += part;
        }
    }
    std::cout << "PointCloud after filtering has: " << cloud_filtered->points.size() << " data points." << std::endl; //*
    pcl::io::savePCDFileASCII (file_path+"pcl_filter.pcd", *cloud_filtered);

    pose_transform();

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_trans(new pcl::PointCloud<pcl::PointXYZ>);
    RCLCPP_INFO(this->get_logger(), "坐标变换完成，开始加载变换后的点云");
    if (pcl::io::loadPCDFile(file_path+"pcl_trans.pcd",*cloud_trans) < 0) {
        RCLCPP_ERROR(this->get_logger(), "Failed to load transformed point cloud: %spcl_trans.pcd", file_path.c_str());
        return false;
    }
    RCLCPP_INFO(this->get_logger(), "变换后点云加载完成，点数: %zu", cloud_trans->points.size());

    const auto selector_executable = std::filesystem::path(
        ament_index_cpp::get_package_prefix("pointcloud_planner")
    ) / "lib" / "pointcloud_planner" / "pcl_select";
    const auto transformed_cloud_path = std::filesystem::path(file_path) / "pcl_trans.pcd";
    const auto roi_cloud_path = std::filesystem::path(file_path) / "pcl_roi.pcd";
    const std::string select_command =
        shell_quote(selector_executable.string()) + " " +
        shell_quote(transformed_cloud_path.string()) + " " +
        shell_quote(roi_cloud_path.string());

    RCLCPP_INFO(this->get_logger(), "启动独立 ROI 选择进程: %s", select_command.c_str());
    const int select_result = std::system(select_command.c_str());
    if (select_result != 0) {
        RCLCPP_ERROR(this->get_logger(), "ROI selection process failed with code %d", select_result);
        return false;
    }
    RCLCPP_INFO(this->get_logger(), "ROI 选择完成，结果保存到: %s", roi_cloud_path.c_str());

    std::string planning_mode;
    double cylinder_view_distance_m;
    get_parameter("planning_mode", planning_mode);
    get_parameter("cylinder_view_distance_m", cylinder_view_distance_m);
    cylinder_view_distance_m = std::max(0.1, cylinder_view_distance_m);

    const bool use_cylinder_preplan = (planning_mode == "cylinder_preplan");
    if (use_cylinder_preplan && !viewer) {
        RCLCPP_WARN(
            this->get_logger(),
            "Cylinder preplan second ROI selection is skipped because ROI selection runs in an external process."
        );
    }
    if (use_cylinder_preplan && viewer) {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_roi_pre(new pcl::PointCloud<pcl::PointXYZ>);
        if (pcl::io::loadPCDFile(file_path + "pcl_roi.pcd", *cloud_roi_pre) != 0 || cloud_roi_pre->points.size() < 8) {
            RCLCPP_WARN(this->get_logger(), "Cylinder preplan mode enabled, but first ROI is insufficient. Keep first ROI for planning.");
        } else {
            Eigen::Vector3d center(0.0, 0.0, 0.0);
            for (const auto &point : cloud_roi_pre->points) {
                center += Eigen::Vector3d(point.x, point.y, point.z);
            }
            center /= static_cast<double>(cloud_roi_pre->points.size());

            Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
            for (const auto &point : cloud_roi_pre->points) {
                Eigen::Vector3d d(point.x - center(0), point.y - center(1), point.z - center(2));
                covariance += d * d.transpose();
            }

            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_solver(covariance);
            if (eig_solver.info() != Eigen::Success) {
                RCLCPP_WARN(this->get_logger(), "Cylinder axis estimation failed. Keep first ROI for planning.");
            } else {
                Eigen::Vector3d axis = eig_solver.eigenvectors().col(2).normalized();
                Eigen::Vector3d roi_normal = eig_solver.eigenvectors().col(0).normalized();
                if (axis.norm() < 1e-8) {
                    RCLCPP_WARN(this->get_logger(), "Cylinder axis norm too small. Keep first ROI for planning.");
                } else {
                    double mean_radius = 0.0;
                    for (const auto &point : cloud_roi_pre->points) {
                        Eigen::Vector3d d(point.x - center(0), point.y - center(1), point.z - center(2));
                        Eigen::Vector3d radial = d - d.dot(axis) * axis;
                        mean_radius += radial.norm();
                    }
                    mean_radius /= static_cast<double>(cloud_roi_pre->points.size());

                    const double view_distance = std::max(cylinder_view_distance_m, 3.0 * mean_radius);

                    // 新逻辑：先取首次 ROI 的切平面，再让该平面上的切线方向在视图中水平。
                    // 视线沿切平面法向；切线方向取圆柱中轴在切平面上的投影。
                    Eigen::Vector3d view_dir = roi_normal;
                    if (view_dir.norm() < 1e-8) {
                        view_dir = Eigen::Vector3d(0.0, 0.0, 1.0);
                    }
                    view_dir.normalize();

                    Eigen::Vector3d tangent_dir = axis - axis.dot(view_dir) * view_dir;
                    if (tangent_dir.norm() < 1e-8) {
                        tangent_dir = eig_solver.eigenvectors().col(1);
                        tangent_dir = tangent_dir - tangent_dir.dot(view_dir) * view_dir;
                    }
                    if (tangent_dir.norm() < 1e-8) {
                        tangent_dir = view_dir.unitOrthogonal();
                    }
                    tangent_dir.normalize();

                    // PCL 相机中：screen_right = view_dir x up。
                    // 要让切线水平，则令 screen_right = tangent_dir => up = tangent_dir x view_dir。
                    Eigen::Vector3d up = tangent_dir.cross(view_dir);
                    if (up.norm() < 1e-8) {
                        up = view_dir.unitOrthogonal();
                    }
                    up.normalize();

                    Eigen::Vector3d view_from = center - view_dir * view_distance;
                    Eigen::Vector3d view_to = center;
                    viewer->setCameraPosition(
                        view_from(0), view_from(1), view_from(2),
                        view_to(0), view_to(1), view_to(2),
                        up(0), up(1), up(2)
                    );

                    is_areapicked = false;
                    RCLCPP_INFO(
                        this->get_logger(),
                        "Cylinder preplan mode: second manual ROI selection started. roi_normal(view_dir)=[%.4f, %.4f, %.4f], tangent_horizontal=[%.4f, %.4f, %.4f], axis=[%.4f, %.4f, %.4f], mean_radius=%.4f m",
                        view_dir(0), view_dir(1), view_dir(2),
                        tangent_dir(0), tangent_dir(1), tangent_dir(2),
                        axis(0), axis(1), axis(2),
                        mean_radius
                    );
                    while (!viewer->wasStopped () && !is_areapicked)
                    {
                        viewer->spinOnce(1, true);
                        std::this_thread::sleep_for(std::chrono::milliseconds(30));
                    }
                }
            }
        }
    }

    if (viewer) {
        viewer->removePointCloud("cloud");
    }

    return true;
}


void pcl_cloudslam::pose_transform()
{
    RCLCPP_INFO(this->get_logger(), "开始执行坐标变换");
    double pose_end[6];
    
    // 使用 get_current_robot_pose 获取实际位姿
    double joint_pos[6];
    double joint_vel[6];
    bool success = get_current_robot_pose(joint_pos, joint_vel, pose_end);
    
    if (!success) {
        RCLCPP_WARN(this->get_logger(), "未能获取机器人位姿，使用默认位姿");
        // 如果获取失败，使用默认位姿
        double default_pose[6] = {0.5, 0.2, 0.3, 0.0, 0.0, 1.57};
        std::copy(default_pose, default_pose + 6, pose_end);
    }
    
    // 将位姿写入文件（可选）
    std::ofstream path_file(plan_path+"Trans_6_b.txt", std::ios::trunc);
    if (!path_file.is_open()) {
        std::cerr << "Failed to open the file." << std::endl;
    }
    for (size_t i = 0; i < 5; i++) {
        path_file << pose_end[i] << " ";
    }
    path_file << pose_end[5] << std::endl;
    path_file.close();
    
    // 日志输出获取到的位姿
    RCLCPP_INFO(this->get_logger(), "使用位姿: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]", 
                pose_end[0], pose_end[1], pose_end[2], 
                pose_end[3], pose_end[4], pose_end[5]);
    
    // 后续的点云变换代码
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ori(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_trans(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointXYZ point_cloud;
    if (pcl::io::loadPCDFile(file_path+"pcl_filter.pcd",*cloud_ori) < 0) {
        RCLCPP_ERROR(this->get_logger(), "Failed to load filtered point cloud: %spcl_filter.pcd", file_path.c_str());
        return;
    }
    RCLCPP_INFO(this->get_logger(), "滤波点云加载完成，点数: %zu", cloud_ori->points.size());
    
    // 计算末端到基坐标系的变换矩阵
    Eigen::Matrix4d end_to_base = calculate_transform_matrix(pose_end);
    if (!end_to_base.allFinite() || !camera_to_end_effector.allFinite()) {
        RCLCPP_ERROR(this->get_logger(), "Invalid transform matrix: contains NaN or Inf");
        return;
    }
    RCLCPP_INFO(this->get_logger(), "变换矩阵计算完成，开始转换点云");
    
    // 对每个点应用变换
    for(const auto& point : cloud_ori->points)
    {
       // 1. 相机坐标系到末端坐标系
        Eigen::Vector4d temp_camera(point.x, point.y, point.z, 1);
        Eigen::Vector4d temp_end = camera_to_end_effector * temp_camera;
        
        // 2. 末端坐标系到基坐标系
        // 这里保留表面点的真实空间位置，不在点云阶段叠加工具尖端偏移。
        // TCP 到探头尖端的固定偏移只在 path_plan() 输出目标 TCP 时补偿一次。
        Eigen::Vector4d temp_base = end_to_base * temp_end;
        
        point_cloud.x = temp_base(0);
        point_cloud.y = temp_base(1);
        point_cloud.z = temp_base(2);
        cloud_trans->push_back(point_cloud);
    }
    
    RCLCPP_INFO(this->get_logger(), "点云转换完成，点数: %zu，开始保存", cloud_trans->points.size());
    if (pcl::io::savePCDFileASCII (file_path+"pcl_trans.pcd", *cloud_trans) < 0) {
        RCLCPP_ERROR(this->get_logger(), "Failed to save transformed point cloud: %spcl_trans.pcd", file_path.c_str());
        return;
    }
    RCLCPP_INFO(this->get_logger(), "变换后点云保存完成");
}

void pcl_cloudslam::areapickingcallback(const pcl::visualization::AreaPickingEvent &event,void *userdata)
{
    (void)userdata;
    pcl::PointCloud<pcl::PointXYZ>::Ptr  secloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::PointCloud<pcl::PointXYZ>::Ptr  cloud_trans(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::io::loadPCDFile(file_path+"pcl_trans.pcd",*cloud_trans);
    std::cout<<"Into here"<<std::endl;
    std::vector<int> indices;
    event.getPointsIndices(indices);
    pcl::IndicesPtr ind_plane=std::make_shared<std::vector<int>>(indices);
    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setInputCloud(cloud_trans);                       //导入点云数据
    extract.setIndices(ind_plane);                      //设置点云索引
    extract.setNegative(false);                  //设置为false，选择索引指向的点导出
    extract.filter(*secloud);                         //输出所选点云
    std::cout<<"Nums selected\t"<<secloud->points.size()<<std::endl;
    pcl::io::savePCDFile(file_path+"pcl_roi.pcd",*secloud);

    is_areapicked = true;
}

bool pcl_cloudslam::refine_roi_by_platform_and_normal()
{
    double platform_plane_threshold;
    double roi_height_min;
    double roi_height_max;
    int roi_normal_k;
    double roi_normal_dot_min;
    double roi_cluster_tolerance;
    int roi_min_cluster_size;
    int roi_max_cluster_size;
    double corner_patch_ratio;
    int platform_candidate_min_points;
    get_parameter("platform_plane_threshold", platform_plane_threshold);
    get_parameter("roi_height_min", roi_height_min);
    get_parameter("roi_height_max", roi_height_max);
    get_parameter("roi_normal_k", roi_normal_k);
    get_parameter("roi_normal_dot_min", roi_normal_dot_min);
    get_parameter("roi_cluster_tolerance", roi_cluster_tolerance);
    get_parameter("roi_min_cluster_size", roi_min_cluster_size);
    get_parameter("roi_max_cluster_size", roi_max_cluster_size);
    get_parameter("corner_patch_ratio", corner_patch_ratio);
    get_parameter("platform_candidate_min_points", platform_candidate_min_points);

    platform_plane_threshold = std::max(1e-4, platform_plane_threshold);
    roi_height_min = std::max(0.0, roi_height_min);
    roi_height_max = std::max(roi_height_min + 1e-4, roi_height_max);
    roi_cluster_tolerance = std::max(1e-4, roi_cluster_tolerance);
    platform_candidate_min_points = std::max(3, platform_candidate_min_points);

    PointCloudXYZ::Ptr cloud_roi(new PointCloudXYZ);
    if (pcl::io::loadPCDFile(file_path + "pcl_roi.pcd", *cloud_roi) != 0 || cloud_roi->points.empty()) {
        RCLCPP_ERROR(get_logger(), "Failed to load non-empty coarse ROI: %s", (file_path + "pcl_roi.pcd").c_str());
        return false;
    }
    RCLCPP_INFO(get_logger(), "Concave ROI refine: coarse ROI points=%zu", cloud_roi->points.size());

    PointCloudXYZ::Ptr platform_candidates = extract_corner_candidates_xy(cloud_roi, corner_patch_ratio);
    pcl::io::savePCDFileASCII(file_path + "pcl_roi_platform_candidates.pcd", *platform_candidates);
    RCLCPP_INFO(
        get_logger(),
        "Concave ROI refine: corner platform candidate points=%zu, patch_ratio=%.3f",
        platform_candidates->points.size(),
        corner_patch_ratio
    );

    PlaneFitResult plane_fit;
    std::string plane_source = "corner_patches";
    const int candidate_min_inliers = std::max(3, platform_candidate_min_points / 2);
    bool plane_ok =
        static_cast<int>(platform_candidates->points.size()) >= platform_candidate_min_points &&
        fit_plane_ransac(platform_candidates, platform_plane_threshold, candidate_min_inliers, &plane_fit);

    if (!plane_ok) {
        plane_source = "full_roi_fallback";
        RCLCPP_WARN(
            get_logger(),
            "Corner platform candidates insufficient or unstable; fallback to full ROI plane RANSAC."
        );
        const int full_roi_min_inliers = std::max(3, static_cast<int>(cloud_roi->points.size() * 0.05));
        plane_ok = fit_plane_ransac(cloud_roi, platform_plane_threshold, full_roi_min_inliers, &plane_fit);
    }

    if (!plane_ok) {
        RCLCPP_ERROR(get_logger(), "Failed to fit platform plane for concave ROI refinement.");
        return false;
    }

    orient_plane_toward_workpiece(cloud_roi, &plane_fit.coefficients);
    Eigen::Vector3d platform_normal = plane_fit.coefficients.head<3>();
    if (platform_normal.norm() < 1e-8) {
        RCLCPP_ERROR(get_logger(), "Fitted platform normal is invalid.");
        return false;
    }
    platform_normal.normalize();
    last_platform_normal_in_base_ = platform_normal;
    has_platform_normal_ = true;

    RCLCPP_INFO(
        get_logger(),
        "Platform plane source=%s, inliers=%d, normal=[%.4f, %.4f, %.4f], d=%.5f",
        plane_source.c_str(),
        plane_fit.inlier_count,
        platform_normal(0),
        platform_normal(1),
        platform_normal(2),
        plane_fit.coefficients(3)
    );

    PointCloudXYZ::Ptr cloud_no_platform = filter_by_platform_height(
        cloud_roi,
        plane_fit.coefficients,
        roi_height_min,
        roi_height_max
    );
    pcl::io::savePCDFileASCII(file_path + "pcl_roi_no_platform.pcd", *cloud_no_platform);
    if (cloud_no_platform->points.empty()) {
        RCLCPP_ERROR(
            get_logger(),
            "Concave ROI refine removed all points after height filtering: height=[%.4f, %.4f]",
            roi_height_min,
            roi_height_max
        );
        return false;
    }
    RCLCPP_INFO(get_logger(), "Concave ROI refine: no-platform points=%zu", cloud_no_platform->points.size());

    PointCloudXYZ::Ptr cloud_no_side = filter_by_normal_dot(
        cloud_no_platform,
        platform_normal,
        roi_normal_k,
        roi_normal_dot_min
    );
    pcl::io::savePCDFileASCII(file_path + "pcl_roi_no_side.pcd", *cloud_no_side);
    if (cloud_no_side->points.empty()) {
        RCLCPP_ERROR(
            get_logger(),
            "Concave ROI refine removed all points after normal filtering: normal_dot_min=%.3f",
            roi_normal_dot_min
        );
        return false;
    }
    RCLCPP_INFO(get_logger(), "Concave ROI refine: no-side points=%zu", cloud_no_side->points.size());

    size_t cluster_count = 0;
    PointCloudXYZ::Ptr cloud_refined = keep_largest_cluster(
        cloud_no_side,
        roi_cluster_tolerance,
        roi_min_cluster_size,
        roi_max_cluster_size,
        &cluster_count
    );
    if (cloud_refined->points.empty()) {
        RCLCPP_ERROR(
            get_logger(),
            "Concave ROI refine found no valid cluster: clusters=%zu, min_cluster_size=%d",
            cluster_count,
            roi_min_cluster_size
        );
        return false;
    }

    pcl::io::savePCDFileASCII(file_path + "pcl_roi_refined.pcd", *cloud_refined);
    RCLCPP_INFO(
        get_logger(),
        "Concave ROI refine complete: clusters=%zu, refined points=%zu",
        cluster_count,
        cloud_refined->points.size()
    );
    return true;
}

bool pcl_cloudslam::fit_local_workpiece_frame_from_refined_roi()
{
    PointCloudXYZ::Ptr cloud_refined(new PointCloudXYZ);
    const std::string roi_path = file_path + "pcl_roi_refined.pcd";
    if (pcl::io::loadPCDFile(roi_path, *cloud_refined) != 0 || cloud_refined->points.empty()) {
        RCLCPP_ERROR(get_logger(), "Failed to load non-empty refined ROI: %s", roi_path.c_str());
        return false;
    }

    WorkpieceFrameParams params;
    get_parameter("workpiece_center_percentile_low", params.center_percentile_low);
    get_parameter("workpiece_center_percentile_high", params.center_percentile_high);
    get_parameter("workpiece_normal_fit_radius", params.normal_fit_radius);
    get_parameter("workpiece_normal_fit_k", params.normal_fit_k);
    get_parameter("workpiece_min_normal_fit_points", params.min_normal_fit_points);
    get_parameter("workpiece_min_roi_points", params.min_roi_points);
    get_parameter("workpiece_axis_projection_min_norm", params.axis_projection_min_norm);

    bool workpiece_use_platform_normal;
    get_parameter("workpiece_use_platform_normal", workpiece_use_platform_normal);
    Eigen::Vector3d preferred_z_axis = Eigen::Vector3d::UnitZ();
    if (workpiece_use_platform_normal && has_platform_normal_) {
        preferred_z_axis = last_platform_normal_in_base_;
    }

    WorkpieceFrameResult result;
    if (!fit_workpiece_frame(cloud_refined, params, preferred_z_axis, &result)) {
        RCLCPP_ERROR(
            get_logger(),
            "Failed to fit local workpiece frame. roi_points=%zu, min_roi_points=%d, normal_fit_radius=%.4f, normal_fit_k=%d, min_normal_points=%d",
            cloud_refined->points.size(),
            params.min_roi_points,
            params.normal_fit_radius,
            params.normal_fit_k,
            params.min_normal_fit_points
        );
        return false;
    }

    T_base_from_workpiece_ = result.T_base_from_workpiece;
    T_workpiece_from_base_ = result.T_workpiece_from_base;
    workpiece_origin_in_base_ = result.origin;
    workpiece_x_axis_in_base_ = result.x_axis;
    workpiece_y_axis_in_base_ = result.y_axis;
    workpiece_z_axis_in_base_ = result.z_axis;
    has_workpiece_frame_ = true;

    const std::string base_from_workpiece_path = file_path + "T_base_from_workpiece.txt";
    const std::string workpiece_from_base_path = file_path + "T_workpiece_from_base.txt";
    if (!save_matrix4d(base_from_workpiece_path, T_base_from_workpiece_) ||
        !save_matrix4d(workpiece_from_base_path, T_workpiece_from_base_))
    {
        RCLCPP_ERROR(get_logger(), "Failed to save workpiece transform matrices.");
        return false;
    }

    const std::string frame_info_path = file_path + "workpiece_frame_info.txt";
    std::ofstream info_file(frame_info_path, std::ios::trunc);
    if (!info_file.is_open()) {
        RCLCPP_ERROR(get_logger(), "Failed to save workpiece frame info: %s", frame_info_path.c_str());
        return false;
    }
    info_file << "origin " << result.origin.transpose() << "\n";
    info_file << "x_axis " << result.x_axis.transpose() << "\n";
    info_file << "y_axis " << result.y_axis.transpose() << "\n";
    info_file << "z_axis " << result.z_axis.transpose() << "\n";
    info_file << "det_R " << result.det_R << "\n";
    info_file << "dot_xy " << result.dot_xy << "\n";
    info_file << "dot_xz " << result.dot_xz << "\n";
    info_file << "dot_yz " << result.dot_yz << "\n";
    info_file << "roi_point_count " << result.roi_point_count << "\n";
    info_file << "normal_fit_point_count " << result.normal_fit_point_count << "\n";
    info_file << "preferred_z_axis " << preferred_z_axis.transpose() << "\n";
    info_file << "used_platform_normal " << (workpiece_use_platform_normal && has_platform_normal_ ? 1 : 0) << "\n";

    RCLCPP_INFO(
        get_logger(),
        "Workpiece frame fitted: origin=[%.5f, %.5f, %.5f], x=[%.4f, %.4f, %.4f], y=[%.4f, %.4f, %.4f], z=[%.4f, %.4f, %.4f], det=%.6f, normal_fit_points=%zu",
        result.origin(0), result.origin(1), result.origin(2),
        result.x_axis(0), result.x_axis(1), result.x_axis(2),
        result.y_axis(0), result.y_axis(1), result.y_axis(2),
        result.z_axis(0), result.z_axis(1), result.z_axis(2),
        result.det_R,
        result.normal_fit_point_count
    );
    RCLCPP_INFO(
        get_logger(),
        "Workpiece frame outputs: %s, %s, %s",
        base_from_workpiece_path.c_str(),
        workpiece_from_base_path.c_str(),
        frame_info_path.c_str()
    );
    return true;
}

bool pcl_cloudslam::transform_refined_roi_to_workpiece_frame()
{
    if (!has_workpiece_frame_) {
        RCLCPP_ERROR(get_logger(), "Workpiece frame is not available, cannot transform refined ROI.");
        return false;
    }

    PointCloudXYZ::Ptr cloud_refined(new PointCloudXYZ);
    const std::string input_path = file_path + "pcl_roi_refined.pcd";
    if (pcl::io::loadPCDFile(input_path, *cloud_refined) != 0 || cloud_refined->points.empty()) {
        RCLCPP_ERROR(get_logger(), "Failed to load non-empty refined ROI: %s", input_path.c_str());
        return false;
    }

    PointCloudXYZ::Ptr cloud_workpiece = transform_cloud_to_workpiece(
        cloud_refined,
        T_workpiece_from_base_
    );
    if (cloud_workpiece->points.empty()) {
        RCLCPP_ERROR(get_logger(), "Transformed workpiece ROI is empty.");
        return false;
    }

    const std::string output_path = file_path + "pcl_roi_refined_workpiece.pcd";
    pcl::io::savePCDFileASCII(output_path, *cloud_workpiece);

    Eigen::Vector3d min_point;
    Eigen::Vector3d max_point;
    if (compute_cloud_bounds(cloud_workpiece, &min_point, &max_point)) {
        RCLCPP_INFO(
            get_logger(),
            "Workpiece ROI transformed: points=%zu, bounds_x=[%.5f, %.5f], bounds_y=[%.5f, %.5f], bounds_z=[%.5f, %.5f]",
            cloud_workpiece->points.size(),
            min_point(0), max_point(0),
            min_point(1), max_point(1),
            min_point(2), max_point(2)
        );
    }
    RCLCPP_INFO(get_logger(), "Workpiece ROI output: %s", output_path.c_str());
    return true;
}

bool pcl_cloudslam::path_plan_concave()
{
    PointCloudXYZ::Ptr cloud_workpiece(new PointCloudXYZ);
    std::string planning_mode;
    get_parameter("planning_mode", planning_mode);
    if (planning_mode == "premodel_concave_surface") {
        double premodel_cone_base_diameter;
        double premodel_cone_generatrix_angle_deg;
        double premodel_cone_sample_spacing;
        get_parameter("premodel_cone_base_diameter", premodel_cone_base_diameter);
        get_parameter("premodel_cone_generatrix_angle_deg", premodel_cone_generatrix_angle_deg);
        get_parameter("premodel_cone_sample_spacing", premodel_cone_sample_spacing);
        cloud_workpiece = build_premodel_cone_cloud(
            premodel_cone_base_diameter,
            premodel_cone_generatrix_angle_deg,
            premodel_cone_sample_spacing
        );
        if (cloud_workpiece->points.empty()) {
            RCLCPP_ERROR(
                get_logger(),
                "Failed to build premodel cone cloud: diameter=%.5f, angle=%.5f deg, spacing=%.5f",
                premodel_cone_base_diameter,
                premodel_cone_generatrix_angle_deg,
                premodel_cone_sample_spacing
            );
            return false;
        }
        const std::string model_path = file_path + "pcl_premodel_concave_workpiece.pcd";
        pcl::io::savePCDFileASCII(model_path, *cloud_workpiece);
        RCLCPP_INFO(
            get_logger(),
            "Premodel concave cone cloud built: points=%zu, diameter=%.5f m, angle=%.5f deg, output=%s",
            cloud_workpiece->points.size(),
            premodel_cone_base_diameter,
            premodel_cone_generatrix_angle_deg,
            model_path.c_str()
        );
    } else if (planning_mode == "function_premodel_surface") {
        double function_premodel_sample_spacing;
        get_parameter("function_premodel_sample_spacing", function_premodel_sample_spacing);
        cloud_workpiece = pointcloudslam_cpp::build_function_premodel_surface_cloud(
            function_premodel_sample_spacing
        );
        if (cloud_workpiece->points.empty()) {
            RCLCPP_ERROR(
                get_logger(),
                "Failed to build function premodel surface cloud: spacing=%.5f",
                function_premodel_sample_spacing
            );
            return false;
        }
        const std::string model_path = file_path + "pcl_function_premodel_workpiece.pcd";
        pcl::io::savePCDFileASCII(model_path, *cloud_workpiece);
        RCLCPP_INFO(
            get_logger(),
            "Function premodel surface cloud built: points=%zu, spacing=%.5f m, output=%s",
            cloud_workpiece->points.size(),
            function_premodel_sample_spacing,
            model_path.c_str()
        );
    } else {
        const std::string input_path = file_path + "pcl_roi_refined_workpiece.pcd";
        if (pcl::io::loadPCDFile(input_path, *cloud_workpiece) != 0 || cloud_workpiece->points.empty()) {
            RCLCPP_ERROR(get_logger(), "Failed to load non-empty workpiece ROI: %s", input_path.c_str());
            return false;
        }
    }

    Eigen::Matrix4d T_base_from_workpiece = T_base_from_workpiece_;
    if (!has_workpiece_frame_) {
        const std::string transform_path = file_path + "T_base_from_workpiece.txt";
        if (!load_matrix4d(transform_path, &T_base_from_workpiece)) {
            RCLCPP_ERROR(get_logger(), "Failed to load transform matrix: %s", transform_path.c_str());
            return false;
        }
    }

    ConcavePathParams params;
    get_parameter("concave_probe_radial_length", params.probe_radial_length);
    get_parameter("concave_radial_step", params.radial_step);
    get_parameter("concave_boundary_margin", params.boundary_margin);
    get_parameter("concave_r_end", params.r_end);
    get_parameter("concave_scan_point_spacing", params.scan_point_spacing);
    get_parameter("concave_delta_phi_min_deg", params.delta_phi_min_deg);
    get_parameter("concave_delta_phi_max_deg", params.delta_phi_max_deg);
    get_parameter("concave_r_fit", params.r_fit);
    get_parameter("concave_phi_fit_deg", params.phi_fit_deg);
    get_parameter("concave_min_fit_points", params.min_fit_points);
    get_parameter("concave_normal_fit_radius", params.normal_fit_radius);
    get_parameter("concave_min_normal_fit_points", params.min_normal_fit_points);
    get_parameter("concave_normal_smoothing_alpha", params.normal_smoothing_alpha);
    get_parameter("concave_feed_step", params.feed_step);
    get_parameter("concave_enable_transition_points", params.enable_transition_points);
    get_parameter("concave_enable_path_smoothing", params.enable_path_smoothing);
    get_parameter("concave_position_smoothing_window", params.position_smoothing_window);
    get_parameter("concave_position_smoothing_order", params.position_smoothing_order);
    get_parameter("concave_position_smoothing_passes", params.position_smoothing_passes);
    get_parameter(
        "concave_position_smoothing_max_deviation",
        params.position_smoothing_max_deviation);
    get_parameter("concave_normal_window", params.normal_smoothing_window);
    get_parameter("concave_normal_smoothing_passes", params.normal_smoothing_passes);
    get_parameter("concave_enable_quintic_transition", params.enable_quintic_transition);
    get_parameter("concave_min_total_path_points", params.min_total_path_points);
    get_parameter("concave_min_valid_points_per_layer", params.min_valid_points_per_layer);
    get_parameter("surface_clearance", params.surface_clearance);
    params.align_x_axis_to_scan_direction = !pointcloudslam_cpp::is_premodel_surface_mode(planning_mode);

    std::string tool_z_align;
    get_parameter("concave_tool_z_align", tool_z_align);
    params.tool_z_negative_normal = (tool_z_align != "positive_normal");

    double tool_mount_rx;
    double tool_mount_ry;
    double tool_mount_rz;
    get_parameter("tool_mount_rx", tool_mount_rx);
    get_parameter("tool_mount_ry", tool_mount_ry);
    get_parameter("tool_mount_rz", tool_mount_rz);
    const Eigen::Matrix3d tool_mount_rotation = rpy_to_rotation_matrix(
        tool_mount_rx,
        tool_mount_ry,
        tool_mount_rz
    );

    ConcavePathResult result;
    if (!generate_concave_path(
            cloud_workpiece,
            T_base_from_workpiece,
            params,
            probe_offset,
            tool_mount_rotation,
            &result))
    {
        RCLCPP_ERROR(
            get_logger(),
            "Concave path planning failed. roi_points=%zu, valid_points=%zu, candidates=%zu, skipped(theta=%zu, normal=%zu, orientation=%zu)",
            cloud_workpiece->points.size(),
            result.valid_path_points,
            result.total_candidate_points,
            result.skipped_theta_fit_points,
            result.skipped_normal_fit_points,
            result.skipped_orientation_points
        );
        return false;
    }

    const std::string path_base_path = plan_path + "path_map_concave.txt";
    std::ofstream path_base_file(path_base_path, std::ios::trunc);
    if (!path_base_file.is_open()) {
        RCLCPP_ERROR(get_logger(), "Failed to open concave base path file: %s", path_base_path.c_str());
        return false;
    }
    for (const auto &pose : result.base_poses) {
        path_base_file << pose(0) << " " << pose(1) << " " << pose(2) << " "
                       << pose(3) << " " << pose(4) << " " << pose(5) << "\n";
    }

    path_base_file.close();
    if (!path_base_file) {
        RCLCPP_ERROR(get_logger(), "Failed to write base path: %s", path_base_path.c_str());
        return false;
    }

    const std::string path_workpiece_path = plan_path + "path_map_concave_workpiece.txt";
    std::ofstream path_workpiece_file(path_workpiece_path, std::ios::trunc);
    if (!path_workpiece_file.is_open()) {
        RCLCPP_ERROR(get_logger(), "Failed to open concave workpiece path file: %s", path_workpiece_path.c_str());
        return false;
    }
    for (const auto &point : result.workpiece_points) {
        path_workpiece_file
            << point.surface_point(0) << " " << point.surface_point(1) << " " << point.surface_point(2) << " "
            << point.normal(0) << " " << point.normal(1) << " " << point.normal(2) << " "
            << point.r << " " << point.theta << " " << point.phi << " "
            << point.layer_id << " " << point.point_id << "\n";
    }

    const std::string debug_path = plan_path + "path_debug_concave.txt";
    std::ofstream debug_file(debug_path, std::ios::trunc);
    if (!debug_file.is_open()) {
        RCLCPP_ERROR(get_logger(), "Failed to open concave debug path file: %s", debug_path.c_str());
        return false;
    }
    debug_file << "r_min " << result.r_min << "\n";
    debug_file << "r_max " << result.r_max << "\n";
    debug_file << "r_95 " << result.r_95 << "\n";
    debug_file << "r_end " << params.r_end << "\n";
    debug_file << "layer_count " << result.layer_count << "\n";
    debug_file << "total_candidate_points " << result.total_candidate_points << "\n";
    debug_file << "valid_path_points " << result.valid_path_points << "\n";
    debug_file << "skipped_theta_fit_points " << result.skipped_theta_fit_points << "\n";
    debug_file << "skipped_normal_fit_points " << result.skipped_normal_fit_points << "\n";
    debug_file << "skipped_orientation_points " << result.skipped_orientation_points << "\n";

    RCLCPP_INFO(
        get_logger(),
        "Concave path planned: layers=%zu, candidates=%zu, valid=%zu, skipped(theta=%zu, normal=%zu, orientation=%zu), r95=%.5f",
        result.layer_count,
        result.total_candidate_points,
        result.valid_path_points,
        result.skipped_theta_fit_points,
        result.skipped_normal_fit_points,
        result.skipped_orientation_points,
        result.r_95
    );
    RCLCPP_INFO(
        get_logger(),
        "Concave path outputs: %s, %s, %s",
        path_base_path.c_str(),
        path_workpiece_path.c_str(),
        debug_path.c_str()
    );
    return true;
}


void pcl_cloudslam::roi_range()
{

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_roi(new pcl::PointCloud<pcl::PointXYZ>);
    std::string planning_mode;
    get_parameter("planning_mode", planning_mode);
    const std::string roi_file = pointcloudslam_cpp::roi_input_file_for_mode(planning_mode);
    if (pcl::io::loadPCDFile(file_path + roi_file, *cloud_roi) != 0 || cloud_roi->points.empty()) {
        RCLCPP_ERROR(get_logger(), "Failed to load non-empty ROI file for mode '%s': %s", planning_mode.c_str(), (file_path + roi_file).c_str());
        roi_range_x(0) = 1.0;
        roi_range_x(1) = 0.0;
        roi_range_y(0) = 1.0;
        roi_range_y(1) = 0.0;
        return;
    }

    double min_x = std::numeric_limits<double>::max();
    double min_y = std::numeric_limits<double>::max();
    double max_x = std::numeric_limits<double>::lowest();
    double max_y = std::numeric_limits<double>::lowest();
    // 遍历点云，计算每个坐标的最小值和最大值
    for (const auto& point : cloud_roi->points) {
        if (point.x < min_x) min_x = point.x;
        if (point.y < min_y) min_y = point.y;
        if (point.x > max_x) max_x = point.x;
        if (point.y > max_y) max_y = point.y;
    }

    double probe_length_m;
    double probe_width_m;
    double probe_boundary_margin_m;
    get_parameter("probe_length_m", probe_length_m);
    get_parameter("probe_width_m", probe_width_m);
    get_parameter("probe_boundary_margin_m", probe_boundary_margin_m);

    probe_length_m = std::max(0.0, probe_length_m);
    probe_width_m = std::max(0.0, probe_width_m);
    probe_boundary_margin_m = std::max(0.0, probe_boundary_margin_m);

    // 约束：探头长边沿 y_step（即 ROI 的 y 方向），短边沿 x 方向。
    // 因此分别按半宽/半长在 x/y 方向内缩。
    const double shrink_x = 0.5 * probe_width_m + probe_boundary_margin_m;
    const double shrink_y = 0.5 * probe_length_m + probe_boundary_margin_m;

    const double roi_x_min = min_x + shrink_x;
    const double roi_x_max = max_x - shrink_x;
    const double roi_y_min = min_y + shrink_y;
    const double roi_y_max = max_y - shrink_y;

    if (roi_x_min >= roi_x_max || roi_y_min >= roi_y_max) {
        RCLCPP_ERROR(
            get_logger(),
            "ROI too small for probe footprint: raw_x=[%.4f, %.4f], raw_y=[%.4f, %.4f], probe=(L=%.4f, W=%.4f), shrink_x=%.4f, shrink_y=%.4f. No valid path region.",
            min_x, max_x, min_y, max_y, probe_length_m, probe_width_m, shrink_x, shrink_y
        );
        roi_range_x(0) = 1.0;
        roi_range_x(1) = 0.0;
        roi_range_y(0) = 1.0;
        roi_range_y(1) = 0.0;
        return;
    }

    roi_range_x(0) = roi_x_min;
    roi_range_x(1) = roi_x_max;
    roi_range_y(0) = roi_y_min;
    roi_range_y(1) = roi_y_max;

    RCLCPP_INFO(
        get_logger(),
        "Probe-aware ROI shrink applied (length along y_step): probe=(L=%.4f, W=%.4f), margin=%.4f, shrink_x=%.4f, shrink_y=%.4f, effective_x=[%.4f, %.4f], effective_y=[%.4f, %.4f]",
        probe_length_m,
        probe_width_m,
        probe_boundary_margin_m,
        shrink_x,
        shrink_y,
        roi_range_x(0),
        roi_range_x(1),
        roi_range_y(0),
        roi_range_y(1)
    );

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_trans(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::io::loadPCDFile(file_path+"pcl_trans.pcd",*cloud_trans);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_border(new pcl::PointCloud<pcl::PointXYZ>);
    for (const auto& point : cloud_trans->points) {
        if (point.x < min_x-BORDER_DIS) continue;
        if (point.y < min_y-BORDER_DIS) continue;
        if (point.x > max_x+BORDER_DIS) continue;
        if (point.y > max_y+BORDER_DIS) continue;

        cloud_border->push_back(point);
    }
    pcl::io::savePCDFile(file_path+"pcl_border.pcd",*cloud_border);

}

void pcl_cloudslam::grid()
{
    if (roi_range_x(0) >= roi_range_x(1) || roi_range_y(0) >= roi_range_y(1)) {
        RCLCPP_ERROR(get_logger(), "Invalid ROI range, skip grid generation.");
        return;
    }

    double x_temp = roi_range_x(0);
    double y_temp = roi_range_y(0);
    bool flag_direction = false;
    double x_step;
    double y_step;
    get_parameter("x_step",x_step);
    get_parameter("y_step",y_step);
    while (x_temp<=roi_range_x(1))
    {
        if(!flag_direction)
        {
            while (y_temp<=roi_range_y(1))
            {
                Eigen::Vector2d point_temp(x_temp,y_temp);
                grid_xy.push_back(point_temp);
                y_temp += y_step;
            }
            y_temp -= y_step;;
            flag_direction = true;
        }
        else
        {
            while (y_temp>=roi_range_y(0))
            {
                Eigen::Vector2d point_temp(x_temp,y_temp);
                grid_xy.push_back(point_temp);
                y_temp -= y_step;
            }
            y_temp += y_step;;
            flag_direction = false;
        }
        x_temp +=x_step;
    }

}

void pcl_cloudslam::polyfit(Eigen::Vector2d point_xy,double (&pose_out)[6])
{
    int n = points_arround.size();
    Eigen::VectorXd point_x(n),point_y(n),point_z(n),point_1(n);
    Eigen::MatrixXd matrix(n,3);
    //Eigen::Vector3d coefficients;
    
    for(int i=0;i<n;i++)
    {
        point_x[i] = points_arround[i](0);
        point_y[i] = points_arround[i](1);
        point_z[i] = points_arround[i](2);
        point_1[i] = 1;
    }
    matrix<<point_x,point_y ,point_1;
    //SVD
    Eigen::JacobiSVD<Eigen::MatrixXd> svd_holder(matrix, Eigen::ComputeThinV | Eigen::ComputeThinU);
    // 构建SVD分解结果
    auto coefficients = svd_holder.solve(point_z);
    
    // coefficients(0)*x + coefficients(1)*y + (-1)*z + coefficients(2) = 0
    pose_out[0] = point_xy(0);
    pose_out[1] = point_xy(1);
    pose_out[2] = coefficients(0)*point_xy(0) + coefficients(1)*point_xy(1) + coefficients(2);

    // 输出局部单位法线，后续在 path_plan() 中做连续姿态传播。
    Eigen::Vector3d normal(-coefficients(0), -coefficients(1), 1.0);
    double norm_len = normal.norm();
    if (norm_len < 1e-8) {
        normal = Eigen::Vector3d(0, 0, 1);
    } else {
        normal /= norm_len;
    }

    pose_out[3] = normal(0);
    pose_out[4] = normal(1);
    pose_out[5] = normal(2);

}

void pcl_cloudslam::path_plan()
{
    if (grid_xy.empty()) {
        RCLCPP_ERROR(get_logger(), "Grid is empty, skip path planning.");
        return;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_trans(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::io::loadPCDFile(file_path+"pcl_border.pcd",*cloud_trans);
    std::cout<<"The range of roi in x is ["<<roi_range_x(0)<<","<<roi_range_x(1)<<"]."<<std::endl;
    std::cout<<"The range of roi in y is ["<<roi_range_y(0)<<","<<roi_range_y(1)<<"]."<<std::endl;
    std::cout<<"The number of point in grid is "<<grid_xy.size()<<"."<<std::endl;
    double distance;
    double normal_smoothing_alpha;
    double tool_mount_rx;
    double tool_mount_ry;
    double tool_mount_rz;
    double surface_clearance;
    double max_dz_step;
    bool enable_turn_z_smoothing;
    double turn_dy_threshold;
    get_parameter("ArroundDistance",distance);
    get_parameter("normal_smoothing_alpha", normal_smoothing_alpha);
    get_parameter("tool_mount_rx", tool_mount_rx);
    get_parameter("tool_mount_ry", tool_mount_ry);
    get_parameter("tool_mount_rz", tool_mount_rz);
    get_parameter("surface_clearance", surface_clearance);
    get_parameter("max_dz_step", max_dz_step);
    get_parameter("enable_turn_z_smoothing", enable_turn_z_smoothing);
    get_parameter("turn_dy_threshold", turn_dy_threshold);
    normal_smoothing_alpha = std::clamp(normal_smoothing_alpha, 0.0, 1.0);
    max_dz_step = std::max(0.0, max_dz_step);
    turn_dy_threshold = std::max(1e-8, turn_dy_threshold);
    Eigen::Matrix3d tool_mount_rotation = rpy_to_rotation_matrix(tool_mount_rx, tool_mount_ry, tool_mount_rz);
    RCLCPP_INFO(get_logger(),"Distance: %3lf",distance);
    RCLCPP_INFO(get_logger(),"Normal smoothing alpha: %3lf",normal_smoothing_alpha);
    RCLCPP_INFO(get_logger(),"Tool mount RPY: [%.3f, %.3f, %.3f]", tool_mount_rx, tool_mount_ry, tool_mount_rz);
    RCLCPP_INFO(get_logger(),"Surface clearance: %.4f m", surface_clearance);
    RCLCPP_INFO(get_logger(),"Path post-process: max_dz_step=%.4f m, turn_z_smoothing=%s, turn_dy_threshold=%.6f", max_dz_step, enable_turn_z_smoothing ? "on" : "off", turn_dy_threshold);
    std::ofstream path_file(plan_path+"path_map.txt", std::ios::trunc);
    if (!path_file.is_open()) {
        std::cerr << "Failed to open the file." << std::endl;
    }
    std::vector<Eigen::Matrix<double, 6, 1>> path_poses;
    bool has_previous_frame = false;
    Eigen::Matrix3d previous_rotation = Eigen::Matrix3d::Identity();
    Eigen::Vector3d previous_smoothed_normal = Eigen::Vector3d::UnitZ();
    bool has_previous_tcp_quaternion = false;
    Eigen::Quaterniond previous_tcp_quaternion = Eigen::Quaterniond::Identity();

for (const auto& point : grid_xy) {
        points_arround.clear();
        for(const auto& point_in_cloud : cloud_trans->points)
        {
            Eigen::Vector2d point_temp(point_in_cloud.x,point_in_cloud.y);
            if((point_temp-point).norm()<distance)
            {
                Eigen::Vector3d point_arround(point_in_cloud.x,point_in_cloud.y,point_in_cloud.z);
                points_arround.push_back(point_arround);
            }
        }
        if(points_arround.size()<4)
        {
            RCLCPP_WARN(get_logger(),"The number of fit points is inadequate.");
            continue;
        }
        else{
            RCLCPP_INFO(get_logger(),"The number of fit points is %ld.",points_arround.size());
            double fit_pose[6];
            polyfit(point,fit_pose);

            Eigen::Vector3d normal(fit_pose[3], fit_pose[4], fit_pose[5]);
            if (has_previous_frame && normal.dot(previous_rotation.col(2)) < 0.0) {
                normal = -normal;
            }

            Eigen::Vector3d smoothed_normal = normal;
            if (has_previous_frame) {
                smoothed_normal = (1.0 - normal_smoothing_alpha) * previous_smoothed_normal +
                                  normal_smoothing_alpha * normal;
                if (smoothed_normal.norm() < 1e-8) {
                    smoothed_normal = normal;
                } else {
                    smoothed_normal.normalize();
                }
                if (smoothed_normal.dot(previous_rotation.col(2)) < 0.0) {
                    smoothed_normal = -smoothed_normal;
                }
            }

            Eigen::Vector3d x_axis;
            if (has_previous_frame) {
                // 将上一点的切向投影到当前切平面，得到最小扭转姿态。
                x_axis = project_to_tangent_plane(previous_rotation.col(0), smoothed_normal);
                if (x_axis.norm() < 1e-8) {
                    x_axis = project_to_tangent_plane(previous_rotation.col(1), smoothed_normal);
                }
            } else {
                x_axis = choose_fallback_tangent(smoothed_normal);
            }

            if (x_axis.norm() < 1e-8) {
                x_axis = choose_fallback_tangent(smoothed_normal);
            }
            x_axis.normalize();

            Eigen::Vector3d y_axis = smoothed_normal.cross(x_axis);
            if (y_axis.norm() < 1e-8) {
                x_axis = choose_fallback_tangent(smoothed_normal);
                y_axis = smoothed_normal.cross(x_axis);
            }
            y_axis.normalize();
            x_axis = y_axis.cross(smoothed_normal).normalized();

            Eigen::Matrix3d scan_rotation;
            scan_rotation.col(0) = x_axis;
            scan_rotation.col(1) = y_axis;
            scan_rotation.col(2) = smoothed_normal;

            // scan_rotation 定义的是扫查参考系；还需乘上 TCP 到探头的固定安装补偿。
            Eigen::Matrix3d tcp_rotation = scan_rotation * tool_mount_rotation;
            Eigen::Quaterniond current_tcp_quaternion;
            Eigen::Vector3d rot_vec = rotation_matrix_to_rotvec_continuous(
                tcp_rotation,
                has_previous_tcp_quaternion,
                previous_tcp_quaternion,
                &current_tcp_quaternion
            );
            double pose_out[6] = {
                fit_pose[0], fit_pose[1], fit_pose[2],
                rot_vec(0), rot_vec(1), rot_vec(2)
            };

            // fit_pose 位置表示表面点；给一个沿局部法线的安全离面量，避免直接碰撞目标。
            Eigen::Vector3d surface_point(fit_pose[0], fit_pose[1], fit_pose[2]);
            Eigen::Vector3d tcp_position = surface_point + smoothed_normal * surface_clearance - tcp_rotation * probe_offset;
            pose_out[0] = tcp_position(0);
            pose_out[1] = tcp_position(1);
            pose_out[2] = tcp_position(2);

            previous_rotation = scan_rotation;
            previous_smoothed_normal = smoothed_normal;
            has_previous_frame = true;
            previous_tcp_quaternion = current_tcp_quaternion;
            has_previous_tcp_quaternion = true;
            
            Eigen::Matrix<double, 6, 1> pose_vec;
            pose_vec << pose_out[0], pose_out[1], pose_out[2], pose_out[3], pose_out[4], pose_out[5];
            path_poses.push_back(pose_vec);
        }
    }

    // 1) Clamp adjacent dz jumps to reduce sudden lift/drop between points.
    if (max_dz_step > 1e-9) {
        for (size_t i = 1; i < path_poses.size(); ++i) {
            double dz = path_poses[i](2) - path_poses[i - 1](2);
            if (std::abs(dz) > max_dz_step) {
                path_poses[i](2) = path_poses[i - 1](2) + std::copysign(max_dz_step, dz);
            }
        }
    }

    // 2) At zigzag turning points, smooth Z locally to suppress corner lift.
    if (enable_turn_z_smoothing && path_poses.size() >= 3) {
        size_t turn_count = 0;
        for (size_t i = 1; i + 1 < path_poses.size(); ++i) {
            double dy0 = path_poses[i](1) - path_poses[i - 1](1);
            double dy1 = path_poses[i + 1](1) - path_poses[i](1);
            if (std::abs(dy0) > turn_dy_threshold && std::abs(dy1) > turn_dy_threshold && dy0 * dy1 < 0.0) {
                double z_smoothed = (path_poses[i - 1](2) + 2.0 * path_poses[i](2) + path_poses[i + 1](2)) / 4.0;
                path_poses[i](2) = z_smoothed;
                ++turn_count;
            }
        }
        RCLCPP_INFO(get_logger(), "Turn-point Z smoothing applied at %zu corners", turn_count);

        // Re-apply dz clamp after smoothing to keep continuity strict.
        if (max_dz_step > 1e-9) {
            for (size_t i = 1; i < path_poses.size(); ++i) {
                double dz = path_poses[i](2) - path_poses[i - 1](2);
                if (std::abs(dz) > max_dz_step) {
                    path_poses[i](2) = path_poses[i - 1](2) + std::copysign(max_dz_step, dz);
                }
            }
        }
    }

    // 3) Unwrap rotvec representation to avoid +/-pi equivalent jumps in exported file.
    if (path_poses.size() >= 2) {
        const double two_pi = 2.0 * M_PI;
        for (size_t i = 1; i < path_poses.size(); ++i) {
            Eigen::Vector3d prev_rv(path_poses[i - 1](3), path_poses[i - 1](4), path_poses[i - 1](5));
            Eigen::Vector3d curr_rv(path_poses[i](3), path_poses[i](4), path_poses[i](5));

            double angle = curr_rv.norm();
            if (angle < 1e-8) {
                continue;
            }

            Eigen::Vector3d axis = curr_rv / angle;
            std::array<Eigen::Vector3d, 3> candidates = {
                curr_rv,
                curr_rv - two_pi * axis,
                curr_rv + two_pi * axis
            };

            double best_dist = std::numeric_limits<double>::max();
            Eigen::Vector3d best_rv = curr_rv;
            for (const auto &cand : candidates) {
                double d = (cand - prev_rv).norm();
                if (d < best_dist) {
                    best_dist = d;
                    best_rv = cand;
                }
            }

            path_poses[i](3) = best_rv(0);
            path_poses[i](4) = best_rv(1);
            path_poses[i](5) = best_rv(2);
        }
    }

    for (const auto &pose_vec : path_poses) {
        path_file << pose_vec(0) << " " << pose_vec(1) << " " << pose_vec(2) << " "
                  << pose_vec(3) << " " << pose_vec(4) << " " << pose_vec(5) << std::endl;
    }

    path_file.close();

}

void pcl_cloudslam::robot_state_callback(const ur5_msg::msg::RobotState::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    latest_robot_state_ = msg;
}

ur5_msg::msg::RobotState::SharedPtr pcl_cloudslam::get_latest_robot_state()
{
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    return latest_robot_state_;
}

bool pcl_cloudslam::get_current_robot_pose(double (&joint_pos)[6], double (&joint_vel)[6], double (&carte_pos)[6])
{
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    if (!latest_robot_state_) {
        return false;
    }
    
    // 使用正确的字段名
    for (int i = 0; i < 6; i++) {
        joint_pos[i] = latest_robot_state_->joint_pos[i];
        joint_vel[i] = latest_robot_state_->joint_vel[i];
        carte_pos[i] = latest_robot_state_->carte_pos[i];
    }
    
    return true;
}

bool pcl_cloudslam::load_camera_transform(const std::string& file_path)
{
    try {
        // 读取JSON文件
        std::ifstream ifs(file_path);
        if (!ifs.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open camera transform file: %s", file_path.c_str());
            return false;
        }
        
        // 读取文件内容
        std::string content((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
        
        // 解析JSON格式
        size_t t_cam2gripper_start = content.find("\"T_cam2gripper\":");
        if (t_cam2gripper_start == std::string::npos) {
            RCLCPP_ERROR(this->get_logger(), "T_cam2gripper section not found in calibration file");
            return false;
        }
        
        // 找到变换矩阵的开始位置
        size_t matrix_start = content.find("[", t_cam2gripper_start);
        if (matrix_start == std::string::npos) {
            RCLCPP_ERROR(this->get_logger(), "Invalid T_cam2gripper format");
            return false;
        }
        
        // 解析4x4变换矩阵
        std::istringstream iss(content.substr(matrix_start));
        char c;
        int row = 0, col = 0;
        
        while (iss >> c && row < 4) {
            if (c == '[') {
                col = 0;
                while (iss >> c && col < 4) {
                    if (c == '-' || std::isdigit(c)) {
                        iss.unget();
                        double value;
                        iss >> value;
                        camera_to_end_effector(row, col) = value;
                        col++;
                    }
                }
                row++;
            }
        }
        
        if (row < 4) {
            RCLCPP_ERROR(this->get_logger(), "Incomplete T_cam2gripper matrix, expected 4 rows, got %d", row);
            return false;
        }

        const std::filesystem::path calibration_path(file_path);
        const std::string color_to_depth_path =
            (calibration_path.parent_path() / "camera_color_to_depth_transform.json").string();
        Eigen::Matrix4d color_to_depth = Eigen::Matrix4d::Identity();
        std::string color_to_depth_error;
        if (!load_json_matrix4d(
                color_to_depth_path,
                "T_color_to_depth",
                &color_to_depth,
                &color_to_depth_error)) {
            RCLCPP_ERROR(
                this->get_logger(),
                "Failed to load color-to-depth camera transform: %s (%s)",
                color_to_depth_path.c_str(),
                color_to_depth_error.c_str()
            );
            return false;
        }
        camera_to_end_effector = camera_to_end_effector * color_to_depth;
        
        RCLCPP_INFO(
            this->get_logger(),
            "Camera transform matrix loaded successfully with color->depth correction: %s",
            color_to_depth_path.c_str()
        );
        return true;
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Error loading camera transform: %s", e.what());
        return false;
    }
}
Eigen::Matrix4d pcl_cloudslam::calculate_transform_matrix(const double pose[6])
{
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    
    // 提取位置信息
    transform(0, 3) = pose[0];  // x
    transform(1, 3) = pose[1];  // y
    transform(2, 3) = pose[2];  // z
    
    // pose[3..5] 优先按 rotation-vector (axis * angle) 解析，若无效则退回为 roll-pitch-yaw (Z-Y-X)
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();

    Eigen::Vector3d rot_vec(pose[3], pose[4], pose[5]);
    double angle = rot_vec.norm();
    if (std::isfinite(angle) && angle > 1e-8) {
        Eigen::Vector3d axis = rot_vec / angle;
        Eigen::AngleAxisd aa(angle, axis);
        R = aa.toRotationMatrix();
    } else {
        // 回退：按 roll-pitch-yaw (Z-Y-X) 解析
        double roll = pose[3];
        double pitch = pose[4];
        double yaw = pose[5];
        Eigen::AngleAxisd rollAngle(roll, Eigen::Vector3d::UnitX());
        Eigen::AngleAxisd pitchAngle(pitch, Eigen::Vector3d::UnitY());
        Eigen::AngleAxisd yawAngle(yaw, Eigen::Vector3d::UnitZ());
        Eigen::Quaterniond q = yawAngle * pitchAngle * rollAngle;
        R = q.toRotationMatrix();
    }

    transform.block<3, 3>(0, 0) = R;
    
    return transform;
}

int main(int argc, char **argv)
{
    const auto package_share_dir = std::filesystem::path(
        ament_index_cpp::get_package_share_directory("pointcloud_planner")
    );
    const auto fastdds_profile = package_share_dir / "config" / "fastdds_no_shm.xml";
    if (setenv("FASTRTPS_DEFAULT_PROFILES_FILE", fastdds_profile.c_str(), 1) != 0) {
        std::cerr << "Failed to set FASTRTPS_DEFAULT_PROFILES_FILE." << std::endl;
        return 1;
    }
    if (setenv("FASTDDS_DEFAULT_PROFILES_FILE", fastdds_profile.c_str(), 1) != 0) {
        std::cerr << "Failed to set FASTDDS_DEFAULT_PROFILES_FILE." << std::endl;
        return 1;
    }

    if (XInitThreads() == 0) {
        std::cerr << "Failed to initialize X11 thread support." << std::endl;
        return 1;
    }

    rclcpp::init(argc, argv);

    auto pcl_handle = std::make_shared<pcl_cloudslam>();
    if (pcl_handle->get_parameter("asm_version").as_int() == 5) {
        if (!pcl_handle->capture_mecheye()) {
            rclcpp::shutdown();
            return 1;
        }
    } else {
        rclcpp::Rate collect_rate(30.0);
        const auto collect_start_time = pcl_handle->now();
        while (rclcpp::ok() && (pcl_handle->now() - collect_start_time).seconds() < 3.0) {
            rclcpp::spin_some(pcl_handle);
            collect_rate.sleep();
        }
        rclcpp::spin_some(pcl_handle);
    }

    auto shutdown_node = []() {
        rclcpp::shutdown();
    };

    if (!pcl_handle->pcl_filter()) {
        RCLCPP_ERROR(pcl_handle->get_logger(), "Point cloud filtering or ROI selection failed.");
        shutdown_node();
        return 1;
    }
    std::string planning_mode;
    pcl_handle->get_parameter("planning_mode", planning_mode);
    if (pointcloudslam_cpp::is_concave_surface_mode(planning_mode)) {
        if (!pcl_handle->refine_roi_by_platform_and_normal()) {
            RCLCPP_ERROR(pcl_handle->get_logger(), "Concave ROI refinement failed, skip path planning.");
            shutdown_node();
            return 1;
        }
        if (!pcl_handle->fit_local_workpiece_frame_from_refined_roi()) {
            RCLCPP_ERROR(pcl_handle->get_logger(), "Workpiece frame fitting failed, skip concave planning.");
            shutdown_node();
            return 1;
        }
        if (!pcl_handle->transform_refined_roi_to_workpiece_frame()) {
            RCLCPP_ERROR(pcl_handle->get_logger(), "Workpiece ROI transform failed, skip concave planning.");
            shutdown_node();
            return 1;
        }
        if (!pcl_handle->path_plan_concave()) {
            RCLCPP_ERROR(pcl_handle->get_logger(), "Concave path planning failed.");
            shutdown_node();
            return 1;
        }
        RCLCPP_INFO(pcl_handle->get_logger(), "Concave path planning complete.");
        shutdown_node();
        return 0;
    }
    pcl_handle->roi_range();
    pcl_handle->grid();
    pcl_handle->path_plan();
    
    shutdown_node();
    return 0;
}
