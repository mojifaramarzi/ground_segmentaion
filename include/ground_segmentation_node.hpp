#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <vector>
#include <CSF.h>

using PointT = pcl::PointXYZ;

class GroundSegmentationNode : public rclcpp::Node
{
public:
    GroundSegmentationNode();

    bool hasNewMessage() const;
    void resetClouds();

    // داده‌های عمومی که Stageها استفاده می‌کنند
    sensor_msgs::msg::PointCloud2::SharedPtr last_msg_;

    std::vector<PointT>     valid_points_;
    std::vector<csf::Point> csf_points_;

    pcl::PointCloud<PointT>::Ptr ground_raw_;
    pcl::PointCloud<PointT>::Ptr obstacle_csf_;
    pcl::PointCloud<PointT>::Ptr ground_cloud_;
    pcl::PointCloud<PointT>::Ptr normal_obstacle_;
    pcl::PointCloud<PointT>::Ptr cloud_filtered_;
    pcl::PointCloud<PointT>::Ptr passthrough_rejected_;
    pcl::PointCloud<PointT>::Ptr cloud_clean_;
    pcl::PointCloud<PointT>::Ptr outlier_rejected_;
    pcl::PointCloud<PointT>::Ptr ground_final_;
    pcl::PointCloud<PointT>::Ptr obstacle_final_;
    pcl::PointCloud<PointT>::Ptr ransac1_obstacle_;
    pcl::PointCloud<PointT>::Ptr ground_in_obstacle_;
    pcl::PointCloud<PointT>::Ptr ransac2_obstacle_;

    // Publisher helper
    void publishClouds(
        const pcl::PointCloud<PointT>::Ptr& ground,
        const pcl::PointCloud<PointT>::Ptr& obstacle,
        const std::string& label);

private:
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr csf_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr csf_obstacle_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac1_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac1_obstacle_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac2_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac2_obstacle_pub_;
};
