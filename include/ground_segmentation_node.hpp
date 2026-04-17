#ifndef GROUND_SEGMENTATION_HPP_
#define GROUND_SEGMENTATION_HPP_

#include <CSF.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <cmath>
#include <string>
#include <vector>

using PointT = pcl::PointXYZ;

// ============================================================
// ساختار برای نگهداری نتایج هر مرحله
// ============================================================
struct SegmentationOutput {
    pcl::PointCloud<PointT>::Ptr ground;
    pcl::PointCloud<PointT>::Ptr obstacle;

    SegmentationOutput() {
        ground   = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
        obstacle = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    }
};

// ============================================================
// کلاس اصلی - کاملاً مستقل از ROS
// ============================================================
class GroundSegmentation {
public:
    GroundSegmentation();
    virtual ~GroundSegmentation() = default;

    // ---- تبدیل و فیلتر اولیه ----
    bool convertAndFilter(
        const pcl::PointCloud<PointT>::Ptr& input_cloud,
        std::vector<PointT>&     valid_points,
        std::vector<csf::Point>& csf_points);

    // ---- اجرای CSF ----
    void runCSF(
        const std::vector<PointT>&     valid_points,
        const std::vector<csf::Point>& csf_points,
        pcl::PointCloud<PointT>::Ptr&  ground_raw,
        pcl::PointCloud<PointT>::Ptr&  obstacle_csf);

    // ---- فیلتر نرمال روی خروجی CSF ----
    void applyNormalFilter(
        const pcl::PointCloud<PointT>::Ptr& ground_raw,
        pcl::PointCloud<PointT>::Ptr&       ground_cloud,
        pcl::PointCloud<PointT>::Ptr&       normal_obstacle);

    // ---- Voxel Downsample ----
    pcl::PointCloud<PointT>::Ptr voxelDownsample(
        const pcl::PointCloud<PointT>::Ptr& input);

    // ---- PassThrough روی محور z ----
    void applyPassThrough(
        const pcl::PointCloud<PointT>::Ptr& input,
        pcl::PointCloud<PointT>::Ptr&       filtered,
        pcl::PointCloud<PointT>::Ptr&       rejected);

    // ---- Radius Outlier Removal ----
    void applyRadiusOutlierRemoval(
        const pcl::PointCloud<PointT>::Ptr& input,
        pcl::PointCloud<PointT>::Ptr&       clean,
        pcl::PointCloud<PointT>::Ptr&       rejected);

    // ---- RANSAC صفحه زمین ----
    void runRANSAC(
        const pcl::PointCloud<PointT>::Ptr& input,
        pcl::PointCloud<PointT>::Ptr&       ground_out,
        pcl::PointCloud<PointT>::Ptr&       obstacle_out);

    // ---- ادغام نتایج نهایی ----
    void mergeClouds(
        pcl::PointCloud<PointT>::Ptr&       ground_final,
        pcl::PointCloud<PointT>::Ptr&       obstacle_final,
        const pcl::PointCloud<PointT>::Ptr& ground_in_obstacle,
        const pcl::PointCloud<PointT>::Ptr& passthrough_rejected,
        const pcl::PointCloud<PointT>::Ptr& obstacle_csf,
        const pcl::PointCloud<PointT>::Ptr& normal_obstacle);

    // ---- پردازش کامل (تابع اصلی که ROS node صدا می‌زند) ----
    void process(
        const pcl::PointCloud<PointT>::Ptr& input_cloud,
        SegmentationOutput& csf_output,
        SegmentationOutput& ransac1_output,
        SegmentationOutput& ransac2_output,
        SegmentationOutput& final_output);

    // ---- پارامترها ----
    struct Parameters {
        // CSF
        double cloth_resolution = 0.4;
        int    rigidness        = 2;
        double time_step        = 0.65;
        double class_threshold  = 0.3;
        int    iterations       = 500;

        // Normal filter
        int    normal_k_search  = 30;
        double normal_z_threshold = 0.85;

        // Voxel
        double voxel_leaf_x = 0.05;
        double voxel_leaf_y = 0.05;
        double voxel_leaf_z = 0.02;

        // PassThrough
        double passthrough_min_z = -2.0;
        double passthrough_max_z =  2.0;

        // Radius Outlier
        double radius_search = 0.5;
        int    min_neighbors = 2;

        // RANSAC
        int    ransac_max_iterations = 600;
        double ransac_distance_threshold = 0.03;
        double ransac_eps_angle_deg = 10.0;
        double ransac_inlier_threshold = 0.04;
    } params;

private:
    GroundSegmentation(const GroundSegmentation&) = delete;
    GroundSegmentation& operator=(const GroundSegmentation&) = delete;
};

#endif // GROUND_SEGMENTATION_HPP_