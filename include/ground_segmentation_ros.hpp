#ifndef GROUND_SEGMENTATION_ROS_HPP_
#define GROUND_SEGMENTATION_ROS_HPP_

/******************************************************************************
 * Ground Segmentation ROS2 Node — Header
 *
 * این فایل تنها اعلان کلاس ROS2 node است.
 * هیچ منطق پردازشی در اینجا وجود ندارد — تمام پردازش در
 * کلاس GroundSegmentation (ground_segmentation.hpp) انجام می‌شود.
 ******************************************************************************/

#include "ground_segmentation.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>

class GroundSegmentationROSNode : public rclcpp::Node
{
public:
    GroundSegmentationROSNode();

private:
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

    void publishClouds(
        const sensor_msgs::msg::PointCloud2::SharedPtr& header_msg,
        const pcl::PointCloud<PointT>::Ptr& ground,
        const pcl::PointCloud<PointT>::Ptr& obstacle,
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub,
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub);

    // شیء پردازشگر (مستقل از ROS)
    GroundSegmentation segmentation_;

    // Subscriber
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;

    // Publisher های نهایی
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;

    // Publisher های میانی برای RViz
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr csf_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr csf_obstacle_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac1_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac1_obstacle_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac2_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac2_obstacle_pub_;
};

#endif // GROUND_SEGMENTATION_ROS_HPP_
