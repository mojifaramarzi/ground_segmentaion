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

struct SegmentationOutput {
    pcl::PointCloud<PointT>::Ptr ground;
    pcl::PointCloud<PointT>::Ptr obstacle;
    SegmentationOutput() {
        ground   = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
        obstacle = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    }
};

class GroundSegmentation {
public:
    GroundSegmentation();
    virtual ~GroundSegmentation() = default;

    bool convertAndFilter(const pcl::PointCloud<PointT>::Ptr& input_cloud, std::vector<PointT>& valid_points, std::vector<csf::Point>& csf_points);
    void runCSF(const std::vector<PointT>& valid_points, const std::vector<csf::Point>& csf_points, pcl::PointCloud<PointT>::Ptr& ground_raw, pcl::PointCloud<PointT>::Ptr& obstacle_csf);
    void applyNormalFilter(const pcl::PointCloud<PointT>::Ptr& ground_raw, pcl::PointCloud<PointT>::Ptr& ground_cloud, pcl::PointCloud<PointT>::Ptr& normal_obstacle);
    pcl::PointCloud<PointT>::Ptr voxelDownsample(const pcl::PointCloud<PointT>::Ptr& input);
    void applyPassThrough(const pcl::PointCloud<PointT>::Ptr& input, pcl::PointCloud<PointT>::Ptr& filtered, pcl::PointCloud<PointT>::Ptr& rejected);
    void applyRadiusOutlierRemoval(const pcl::PointCloud<PointT>::Ptr& input, pcl::PointCloud<PointT>::Ptr& clean, pcl::PointCloud<PointT>::Ptr& rejected);
    void runRANSAC(const pcl::PointCloud<PointT>::Ptr& input, pcl::PointCloud<PointT>::Ptr& ground_out, pcl::PointCloud<PointT>::Ptr& obstacle_out);
    void mergeClouds(pcl::PointCloud<PointT>::Ptr& ground_final, pcl::PointCloud<PointT>::Ptr& obstacle_final, const pcl::PointCloud<PointT>::Ptr& ground_in_obstacle, const pcl::PointCloud<PointT>::Ptr& passthrough_rejected, const pcl::PointCloud<PointT>::Ptr& obstacle_csf, const pcl::PointCloud<PointT>::Ptr& normal_obstacle);
    void process(const pcl::PointCloud<PointT>::Ptr& input_cloud, SegmentationOutput& csf_output, SegmentationOutput& ransac1_output, SegmentationOutput& ransac2_output, SegmentationOutput& final_output);

    struct Parameters {
        // ── Enable / Disable مراحل ─────────────────────────────────────────
        bool enable_csf         = true;   // CSF cloth simulation
        bool enable_voxel       = true;   // Voxel downsampling
        bool enable_passthrough = true;   // PassThrough filter (z-axis)
        bool enable_outlier     = true;   // Radius outlier removal
        bool enable_ransac1     = true;   // RANSAC مرحله اول
        bool enable_ransac2     = true;   // RANSAC مرحله دوم

        // ── CSF ────────────────────────────────────────────────────────────
        double cloth_resolution = 0.4;
        int    rigidness        = 2;
        double time_step        = 0.65;
        double class_threshold  = 0.3;
        int    iterations       = 500;

        // ── Normal filter ──────────────────────────────────────────────────
        int    normal_k_search    = 30;
        double normal_z_threshold = 0.85;

        // ── Voxel ──────────────────────────────────────────────────────────
        double voxel_leaf_x = 0.05;
        double voxel_leaf_y = 0.05;
        double voxel_leaf_z = 0.02;

        // ── PassThrough ────────────────────────────────────────────────────
        double passthrough_min_z = -2.0;
        double passthrough_max_z =  2.0;

        // ── Radius Outlier ─────────────────────────────────────────────────
        double radius_search = 0.5;
        int    min_neighbors = 2;

        // ── RANSAC ─────────────────────────────────────────────────────────
        int    ransac_max_iterations     = 600;
        double ransac_distance_threshold = 0.03;
        double ransac_eps_angle_deg      = 10.0;
        double ransac_inlier_threshold   = 0.04;
    } params;

private:
    GroundSegmentation(const GroundSegmentation&) = delete;
    GroundSegmentation& operator=(const GroundSegmentation&) = delete;

    // ── متغیرهای میانی پردازش (member variables) ──────────────────────────
    // این متغیرها در هر فراخوانی process() مقداردهی مجدد می‌شوند

    // نقاط معتبر ورودی
    std::vector<PointT>     valid_points_;
    std::vector<csf::Point> csf_points_;

    // خروجی CSF
    pcl::PointCloud<PointT>::Ptr ground_raw_          = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>); // زمین خام CSF
    pcl::PointCloud<PointT>::Ptr obstacle_csf_        = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>); // موانع CSF

    // خروجی Normal filter
    pcl::PointCloud<PointT>::Ptr ground_cloud_        = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>); // زمین بعد از فیلتر نرمال
    pcl::PointCloud<PointT>::Ptr normal_obstacle_     = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>); // نقاطی که نرمال آن‌ها زمین نیست

    // خروجی Voxel + PassThrough
    pcl::PointCloud<PointT>::Ptr cloud_filtered_      = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>); // بعد از passthrough
    pcl::PointCloud<PointT>::Ptr passthrough_rejected_= pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>); // رد شده توسط passthrough

    // خروجی Outlier Removal
    pcl::PointCloud<PointT>::Ptr cloud_clean_         = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>); // بعد از حذف outlier
    pcl::PointCloud<PointT>::Ptr outlier_rejected_    = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>); // outlier های حذف شده

    // خروجی RANSAC دوم
    pcl::PointCloud<PointT>::Ptr ground_in_obstacle_  = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>); // زمین پیدا شده در موانع RANSAC1
};

#endif // GROUND_SEGMENTATION_HPP_
