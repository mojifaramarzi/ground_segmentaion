#include "ground_segmentation_node.hpp"
#include <iostream>

// ============================================================
//  Constructor — مقادیر پیش‌فرض پارامترها در struct تعریف شده‌اند
//  مقداردهی اولیه pointer ها در hpp انجام شده است
// ============================================================
GroundSegmentation::GroundSegmentation()
{
    // مقداردهی pointer ها در تعریف member variable ها در hpp انجام شده است
}

// ============================================================
//  تبدیل و فیلتر نقاط نامعتبر
// ============================================================
bool GroundSegmentation::convertAndFilter(
    const pcl::PointCloud<PointT>::Ptr& input_cloud,
    std::vector<PointT>&     valid_points,
    std::vector<csf::Point>& csf_points)
{
    if (input_cloud->empty()) return false;

    for (const auto& p : input_cloud->points)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            continue;
        if (p.x == 0.0f && p.y == 0.0f && p.z == 0.0f)
            continue;

        valid_points.push_back(p);

        csf::Point pt;
        pt.x =  p.x;
        pt.y =  p.y;
        pt.z = -p.z;
        csf_points.push_back(pt);
    }
    return !csf_points.empty();
}

// ============================================================
//  اجرای CSF
// ============================================================
void GroundSegmentation::runCSF(
    const std::vector<PointT>&     valid_points,
    const std::vector<csf::Point>& csf_points,
    pcl::PointCloud<PointT>::Ptr&  ground_raw,
    pcl::PointCloud<PointT>::Ptr&  obstacle_csf)
{
    CSF csf;
    csf.params.cloth_resolution = params.cloth_resolution;
    csf.params.rigidness        = params.rigidness;
    csf.params.time_step        = params.time_step;
    csf.params.class_threshold  = params.class_threshold;
    csf.params.interations      = params.iterations;
    csf.setPointCloud(const_cast<std::vector<csf::Point>&>(csf_points));

    std::vector<int> ground_indices, obstacle_indices;
    csf.do_filtering(ground_indices, obstacle_indices);

    ground_raw->reserve(ground_indices.size());
    obstacle_csf->reserve(obstacle_indices.size());

    for (int idx : ground_indices)
        ground_raw->points.push_back(valid_points[idx]);
    for (int idx : obstacle_indices)
        obstacle_csf->points.push_back(valid_points[idx]);
}

// ============================================================
//  فیلتر نرمال روی خروجی CSF
// ============================================================
void GroundSegmentation::applyNormalFilter(
    const pcl::PointCloud<PointT>::Ptr& ground_raw,
    pcl::PointCloud<PointT>::Ptr&       ground_cloud,
    pcl::PointCloud<PointT>::Ptr&       normal_obstacle)
{
    pcl::NormalEstimation<PointT, pcl::Normal> ne;
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<PointT>::Ptr  tree(new pcl::search::KdTree<PointT>);

    ne.setInputCloud(ground_raw);
    ne.setSearchMethod(tree);
    ne.setKSearch(params.normal_k_search);
    ne.compute(*normals);

    ground_cloud->reserve(ground_raw->size());

    for (size_t i = 0; i < ground_raw->points.size(); i++)
    {
        float nz = std::fabs(normals->points[i].normal_z);
        if (nz > params.normal_z_threshold)
            ground_cloud->points.push_back(ground_raw->points[i]);
        else
            normal_obstacle->points.push_back(ground_raw->points[i]);
    }

    std::cout << "[DEBUG] CSF ground: " << ground_raw->size()
              << " | after normal: " << ground_cloud->size()
              << " | normal_obstacle: " << normal_obstacle->size() << std::endl;
}

// ============================================================
//  Voxel Downsample
// ============================================================
pcl::PointCloud<PointT>::Ptr GroundSegmentation::voxelDownsample(
    const pcl::PointCloud<PointT>::Ptr& input)
{
    pcl::PointCloud<PointT>::Ptr output(new pcl::PointCloud<PointT>);
    pcl::VoxelGrid<PointT> voxel;
    voxel.setInputCloud(input);
    voxel.setLeafSize(params.voxel_leaf_x, params.voxel_leaf_y, params.voxel_leaf_z);
    voxel.filter(*output);
    return output;
}

// ============================================================
//  PassThrough روی محور z
// ============================================================
void GroundSegmentation::applyPassThrough(
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr&       filtered,
    pcl::PointCloud<PointT>::Ptr&       rejected)
{
    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(input);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(params.passthrough_min_z, params.passthrough_max_z);

    pass.setNegative(false);
    pass.filter(*filtered);

    pass.setNegative(true);
    pass.filter(*rejected);

    std::cout << "[DEBUG] after voxel: " << input->size()
              << " | after passthrough: " << filtered->size()
              << " | passthrough_rejected: " << rejected->size() << std::endl;
}

// ============================================================
//  Radius Outlier Removal
// ============================================================
void GroundSegmentation::applyRadiusOutlierRemoval(
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr&       clean,
    pcl::PointCloud<PointT>::Ptr&       rejected)
{
    pcl::RadiusOutlierRemoval<PointT> outrem;
    outrem.setInputCloud(input);
    outrem.setRadiusSearch(params.radius_search);
    outrem.setMinNeighborsInRadius(params.min_neighbors);

    outrem.setNegative(false);
    outrem.filter(*clean);

    outrem.setNegative(true);
    outrem.filter(*rejected);

    std::cout << "[DEBUG] after outlier removal: " << clean->size()
              << " | outlier_rejected: " << rejected->size() << std::endl;
}

// ============================================================
//  RANSAC صفحه زمین
// ============================================================
void GroundSegmentation::runRANSAC(
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr&       ground_out,
    pcl::PointCloud<PointT>::Ptr&       obstacle_out)
{
    pcl::SACSegmentation<PointT>  seg;
    pcl::PointIndices::Ptr        inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr   coef(new pcl::ModelCoefficients);

    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(params.ransac_max_iterations);
    seg.setDistanceThreshold(params.ransac_distance_threshold);
    seg.setAxis(Eigen::Vector3f(0, 0, 1));
    seg.setEpsAngle(params.ransac_eps_angle_deg * M_PI / 180.0);
    seg.setInputCloud(input);
    seg.segment(*inliers, *coef);

    std::cout << "[DEBUG] RANSAC inliers: " << inliers->indices.size()
              << " / " << input->size() << std::endl;

    if (inliers->indices.empty() || coef->values.size() < 4)
    {
        std::cout << "[WARN] RANSAC failed — all input → obstacle" << std::endl;
        *obstacle_out = *input;
        return;
    }

    float a    = coef->values[0];
    float b    = coef->values[1];
    float c    = coef->values[2];
    float d    = coef->values[3];
    float norm = std::sqrt(a*a + b*b + c*c);

    if (norm < 1e-6f)
    {
        std::cout << "[WARN] RANSAC plane normal is zero" << std::endl;
        *obstacle_out = *input;
        return;
    }

    std::cout << "[INFO] RANSAC plane: [" << a << " " << b << " " << c << " " << d << "]" << std::endl;

    ground_out->reserve(input->size());
    obstacle_out->reserve(input->size());

    for (const auto& p : input->points)
    {
        float dist = std::fabs(a*p.x + b*p.y + c*p.z + d) / norm;
        if (dist < params.ransac_inlier_threshold)
            ground_out->points.push_back(p);
        else
            obstacle_out->points.push_back(p);
    }

    std::cout << "[DEBUG] RANSAC → ground: " << ground_out->size()
              << " | obstacle: " << obstacle_out->size() << std::endl;
}

// ============================================================
//  ادغام نتایج نهایی
// ============================================================
void GroundSegmentation::mergeClouds(
    pcl::PointCloud<PointT>::Ptr&       ground_final,
    pcl::PointCloud<PointT>::Ptr&       obstacle_final,
    const pcl::PointCloud<PointT>::Ptr& ground_in_obstacle,
    const pcl::PointCloud<PointT>::Ptr& passthrough_rejected,
    const pcl::PointCloud<PointT>::Ptr& obstacle_csf,
    const pcl::PointCloud<PointT>::Ptr& normal_obstacle)
{
    *ground_final   += *ground_in_obstacle;

    *obstacle_final += *passthrough_rejected;
    *obstacle_final += *obstacle_csf;
    *obstacle_final += *normal_obstacle;

    std::cout << "[DEBUG] final ground: " << ground_final->size()
              << " | final obstacle: " << obstacle_final->size() << std::endl;
}

// ============================================================
//  پردازش کامل (تابع اصلی)
//  از member variable ها استفاده می‌کند — نه local variable
// ============================================================
void GroundSegmentation::process(
    const pcl::PointCloud<PointT>::Ptr& input_cloud,
    SegmentationOutput& csf_output,
    SegmentationOutput& ransac1_output,
    SegmentationOutput& ransac2_output,
    SegmentationOutput& final_output)
{
    // ── reset تمام member variable ها قبل از پردازش جدید ──────────────────
    valid_points_.clear();
    csf_points_.clear();
    ground_raw_->clear();
    obstacle_csf_->clear();
    ground_cloud_->clear();
    normal_obstacle_->clear();
    cloud_filtered_->clear();
    passthrough_rejected_->clear();
    cloud_clean_->clear();
    outlier_rejected_->clear();
    ground_in_obstacle_->clear();

    // ── فیلتر اولیه ───────────────────────────────────────────────────────
    if (!convertAndFilter(input_cloud, valid_points_, csf_points_)) {
        std::cout << "[WARN] No valid points after filtering" << std::endl;
        return;
    }

    // ── مرحله ۱: CSF ──────────────────────────────────────────────────────
    if (params.enable_csf) {
        runCSF(valid_points_, csf_points_, ground_raw_, obstacle_csf_);
    } else {
        // bypass: همه نقاط وارد مرحله بعد می‌شوند
        for (const auto& p : valid_points_) ground_raw_->points.push_back(p);
        std::cout << "[INFO] CSF disabled — bypass" << std::endl;
    }
    *csf_output.ground   = *ground_raw_;
    *csf_output.obstacle = *obstacle_csf_;

    if (ground_raw_->empty()) {
        std::cout << "[WARN] ground_raw is empty after CSF" << std::endl;
        *final_output.obstacle = *obstacle_csf_;
        return;
    }

    // ── مرحله ۲: Normal filter (همیشه اجرا می‌شود — جزء CSF است) ─────────
    applyNormalFilter(ground_raw_, ground_cloud_, normal_obstacle_);

    if (ground_cloud_->empty()) {
        std::cout << "[WARN] ground_cloud is empty after normal filter" << std::endl;
        *obstacle_csf_ += *normal_obstacle_;
        *final_output.obstacle = *obstacle_csf_;
        return;
    }

    // ── مرحله ۳: Voxel Downsample ─────────────────────────────────────────
    pcl::PointCloud<PointT>::Ptr cloud_ds(new pcl::PointCloud<PointT>);
    if (params.enable_voxel) {
        cloud_ds = voxelDownsample(ground_cloud_);
        std::cout << "[INFO] Voxel: " << ground_cloud_->size() << " → " << cloud_ds->size() << std::endl;
    } else {
        *cloud_ds = *ground_cloud_;
        std::cout << "[INFO] Voxel disabled — bypass" << std::endl;
    }

    // ── مرحله ۴: PassThrough ──────────────────────────────────────────────
    if (params.enable_passthrough) {
        applyPassThrough(cloud_ds, cloud_filtered_, passthrough_rejected_);
    } else {
        *cloud_filtered_ = *cloud_ds;
        std::cout << "[INFO] PassThrough disabled — bypass" << std::endl;
    }

    if (cloud_filtered_->empty()) {
        std::cout << "[WARN] cloud_filtered is empty" << std::endl;
        *final_output.ground = *ground_cloud_;
        *obstacle_csf_ += *normal_obstacle_;
        *obstacle_csf_ += *passthrough_rejected_;
        *final_output.obstacle = *obstacle_csf_;
        return;
    }

    // ── مرحله ۵: Radius Outlier Removal ───────────────────────────────────
    if (params.enable_outlier) {
        applyRadiusOutlierRemoval(cloud_filtered_, cloud_clean_, outlier_rejected_);
    } else {
        *cloud_clean_ = *cloud_filtered_;
        std::cout << "[INFO] Outlier removal disabled — bypass" << std::endl;
    }

    if (cloud_clean_->empty()) {
        std::cout << "[WARN] cloud_clean is empty" << std::endl;
        *final_output.ground = *ground_cloud_;
        *obstacle_csf_ += *normal_obstacle_;
        *obstacle_csf_ += *passthrough_rejected_;
        *obstacle_csf_ += *outlier_rejected_;
        *final_output.obstacle = *obstacle_csf_;
        return;
    }

    // ── مرحله ۶: RANSAC اول ───────────────────────────────────────────────
    if (params.enable_ransac1) {
        runRANSAC(cloud_clean_, final_output.ground, ransac1_output.obstacle);
        *ransac1_output.ground = *final_output.ground;
    } else {
        *final_output.ground      = *cloud_clean_;
        *ransac1_output.ground    = *cloud_clean_;
        std::cout << "[INFO] RANSAC1 disabled — bypass" << std::endl;
    }

    // ── مرحله ۷: RANSAC دوم ───────────────────────────────────────────────
    if (params.enable_ransac2 && !ransac1_output.obstacle->empty()) {
        runRANSAC(ransac1_output.obstacle, ground_in_obstacle_, ransac2_output.obstacle);
        *ransac2_output.ground = *ground_in_obstacle_;
    } else {
        if (!params.enable_ransac2)
            std::cout << "[INFO] RANSAC2 disabled — bypass" << std::endl;
        *ransac2_output.obstacle = *ransac1_output.obstacle;
    }

    // ── مرحله ۸: ادغام نهایی ──────────────────────────────────────────────
    mergeClouds(final_output.ground, final_output.obstacle,
                ground_in_obstacle_, passthrough_rejected_,
                obstacle_csf_, normal_obstacle_);
}