#ifndef GROUND_SEGMENTATION_NODE_HPP_
#define GROUND_SEGMENTATION_NODE_HPP_

#include <CSF.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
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
#include <unordered_set>

using PointT = pcl::PointXYZ;

class GroundSegmentationNode : public rclcpp::Node
{
public:
    GroundSegmentationNode();
    virtual ~GroundSegmentationNode() = default;

protected:
    // ---- تبدیل و فیلتر اولیه ----
    bool convertAndFilter(
        const sensor_msgs::msg::PointCloud2::SharedPtr& msg,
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
        pcl::PointCloud<PointT>::Ptr&       obstacle_out,
        const std::string&                  label);

    // ---- ادغام نتایج نهایی ----
    void mergeClouds(
        pcl::PointCloud<PointT>::Ptr&       ground_final,
        pcl::PointCloud<PointT>::Ptr&       obstacle_final,
        const pcl::PointCloud<PointT>::Ptr& ground_in_obstacle,
        const pcl::PointCloud<PointT>::Ptr& passthrough_rejected,
        const pcl::PointCloud<PointT>::Ptr& obstacle_csf,
        const pcl::PointCloud<PointT>::Ptr& normal_obstacle);

    // ---- انتشار ابرنقاط ----
    void publishClouds(
        const sensor_msgs::msg::PointCloud2::SharedPtr& header_msg,
        const pcl::PointCloud<PointT>::Ptr& ground,
        const pcl::PointCloud<PointT>::Ptr& obstacle,
        const std::string& label);

private:
    // ---- Callback اصلی ----
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

    // ---- Subscriber ----
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;

    // ---- Publisher های نهایی ----
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;

    // ---- Publisher های میانی برای RViz ----
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr csf_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr csf_obstacle_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac1_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac1_obstacle_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac2_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac2_obstacle_pub_;

    // ---- کپی ممنوع ----
    GroundSegmentationNode(const GroundSegmentationNode&) = delete;
    GroundSegmentationNode& operator=(const GroundSegmentationNode&) = delete;
};

#endif // GROUND_SEGMENTATION_NODE_HPP_