#include "ground_segmentation_node.hpp"
#include <pcl_conversions/pcl_conversions.h>

GroundSegmentationNode::GroundSegmentationNode()
    : Node("ground_segmentation_node")
{
    std::string input_topic = "/rslidar_points";
    this->declare_parameter("input_topic", input_topic);
    this->get_parameter("input_topic", input_topic);

    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic,
        rclcpp::SensorDataQoS(),
        std::bind(&GroundSegmentationNode::cloudCallback, this, std::placeholders::_1));

    ground_pub_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ground_cloud",   10);
    obstacle_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/obstacle_cloud", 10);

    csf_ground_pub_       = this->create_publisher<sensor_msgs::msg::PointCloud2>("/csf/ground",       10);
    csf_obstacle_pub_     = this->create_publisher<sensor_msgs::msg::PointCloud2>("/csf/obstacle",     10);
    ransac1_ground_pub_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ransac1/ground",   10);
    ransac1_obstacle_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ransac1/obstacle", 10);
    ransac2_ground_pub_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ransac2/ground",   10);
    ransac2_obstacle_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ransac2/obstacle", 10);

    ground_raw_           = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    obstacle_csf_         = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    ground_cloud_         = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    normal_obstacle_      = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    cloud_filtered_       = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    passthrough_rejected_ = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    cloud_clean_          = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    outlier_rejected_     = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    ground_final_         = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    obstacle_final_       = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    ransac1_obstacle_     = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    ground_in_obstacle_   = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    ransac2_obstacle_     = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
}

bool GroundSegmentationNode::hasNewMessage() const
{
    return last_msg_ != nullptr;
}

void GroundSegmentationNode::resetClouds()
{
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
    ground_final_->clear();
    obstacle_final_->clear();
    ransac1_obstacle_->clear();
    ground_in_obstacle_->clear();
    ransac2_obstacle_->clear();
}

void GroundSegmentationNode::cloudCallback(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    last_msg_ = msg;
}

void GroundSegmentationNode::publishClouds(
    const pcl::PointCloud<PointT>::Ptr& ground,
    const pcl::PointCloud<PointT>::Ptr& obstacle,
    const std::string& label)
{
    sensor_msgs::msg::PointCloud2 g_msg, o_msg;
    pcl::toROSMsg(*ground, g_msg);
    pcl::toROSMsg(*obstacle, o_msg);

    g_msg.header = last_msg_->header;
    o_msg.header = last_msg_->header;

    if (label == "CSF") {
        csf_ground_pub_->publish(g_msg);
        csf_obstacle_pub_->publish(o_msg);
    }
    else if (label == "RANSAC1") {
        ransac1_ground_pub_->publish(g_msg);
        ransac1_obstacle_pub_->publish(o_msg);
    }
    else if (label == "RANSAC2") {
        ransac2_ground_pub_->publish(g_msg);
        ransac2_obstacle_pub_->publish(o_msg);
    }
    else {
        ground_pub_->publish(g_msg);
        obstacle_pub_->publish(o_msg);
    }
}
