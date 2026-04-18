/******************************************************************************
 * Ground Segmentation ROS2 Node
 *
 * این فایل تنها لایه ROS2 است و هیچ منطق پردازشی ندارد.
 * تمام پردازش در کلاس GroundSegmentation انجام می‌شود.
 *
 * پارامترهای enable/disable (همه bool، default: true):
 *   enable.csf          ← CSF cloth simulation
 *   enable.voxel        ← Voxel downsampling
 *   enable.passthrough  ← PassThrough filter روی محور z
 *   enable.outlier      ← Radius outlier removal
 *   enable.ransac1      ← RANSAC مرحله اول
 *   enable.ransac2      ← RANSAC مرحله دوم
 *
 * در صورت disable شدن هر مرحله، ورودی آن مرحله مستقیماً به مرحله بعد bypass می‌شود.
 ******************************************************************************/

#include "ground_segmentation_node.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>

// ============================================================
//  کلاس ROS2 Node - فقط لایه ارتباطی
// ============================================================
class GroundSegmentationROSNode : public rclcpp::Node
{
public:
    GroundSegmentationROSNode()
        : Node("ground_segmentation_node")
    {
        // ─── topic ورودی ───────────────────────────────────────────────────
        std::string input_topic = "/rslidar_points";
        declare_parameter("input_topic", input_topic);
        get_parameter("input_topic", input_topic);

        // ─── پارامترهای enable/disable مراحل ───────────────────────────────
        declare_parameter("enable.csf",         true);
        declare_parameter("enable.voxel",        true);
        declare_parameter("enable.passthrough",  true);
        declare_parameter("enable.outlier",      true);
        declare_parameter("enable.ransac1",      true);
        declare_parameter("enable.ransac2",      true);

        get_parameter("enable.csf",         segmentation_.params.enable_csf);
        get_parameter("enable.voxel",        segmentation_.params.enable_voxel);
        get_parameter("enable.passthrough",  segmentation_.params.enable_passthrough);
        get_parameter("enable.outlier",      segmentation_.params.enable_outlier);
        get_parameter("enable.ransac1",      segmentation_.params.enable_ransac1);
        get_parameter("enable.ransac2",      segmentation_.params.enable_ransac2);

        // ─── پارامترهای tune الگوریتم ──────────────────────────────────────
        declare_parameter("csf.cloth_resolution", segmentation_.params.cloth_resolution);
        declare_parameter("csf.rigidness",        segmentation_.params.rigidness);
        declare_parameter("csf.time_step",        segmentation_.params.time_step);
        declare_parameter("csf.class_threshold",  segmentation_.params.class_threshold);
        declare_parameter("csf.iterations",       segmentation_.params.iterations);

        declare_parameter("normal.k_search",    segmentation_.params.normal_k_search);
        declare_parameter("normal.z_threshold", segmentation_.params.normal_z_threshold);

        declare_parameter("voxel.leaf_x", segmentation_.params.voxel_leaf_x);
        declare_parameter("voxel.leaf_y", segmentation_.params.voxel_leaf_y);
        declare_parameter("voxel.leaf_z", segmentation_.params.voxel_leaf_z);

        declare_parameter("passthrough.min_z", segmentation_.params.passthrough_min_z);
        declare_parameter("passthrough.max_z", segmentation_.params.passthrough_max_z);

        declare_parameter("outlier.radius_search", segmentation_.params.radius_search);
        declare_parameter("outlier.min_neighbors", segmentation_.params.min_neighbors);

        declare_parameter("ransac.max_iterations",     segmentation_.params.ransac_max_iterations);
        declare_parameter("ransac.distance_threshold", segmentation_.params.ransac_distance_threshold);
        declare_parameter("ransac.eps_angle_deg",      segmentation_.params.ransac_eps_angle_deg);
        declare_parameter("ransac.inlier_threshold",   segmentation_.params.ransac_inlier_threshold);

        get_parameter("csf.cloth_resolution", segmentation_.params.cloth_resolution);
        get_parameter("csf.rigidness",        segmentation_.params.rigidness);
        get_parameter("csf.time_step",        segmentation_.params.time_step);
        get_parameter("csf.class_threshold",  segmentation_.params.class_threshold);
        get_parameter("csf.iterations",       segmentation_.params.iterations);

        get_parameter("normal.k_search",    segmentation_.params.normal_k_search);
        get_parameter("normal.z_threshold", segmentation_.params.normal_z_threshold);

        get_parameter("voxel.leaf_x", segmentation_.params.voxel_leaf_x);
        get_parameter("voxel.leaf_y", segmentation_.params.voxel_leaf_y);
        get_parameter("voxel.leaf_z", segmentation_.params.voxel_leaf_z);

        get_parameter("passthrough.min_z", segmentation_.params.passthrough_min_z);
        get_parameter("passthrough.max_z", segmentation_.params.passthrough_max_z);

        get_parameter("outlier.radius_search", segmentation_.params.radius_search);
        get_parameter("outlier.min_neighbors", segmentation_.params.min_neighbors);

        get_parameter("ransac.max_iterations",     segmentation_.params.ransac_max_iterations);
        get_parameter("ransac.distance_threshold", segmentation_.params.ransac_distance_threshold);
        get_parameter("ransac.eps_angle_deg",      segmentation_.params.ransac_eps_angle_deg);
        get_parameter("ransac.inlier_threshold",   segmentation_.params.ransac_inlier_threshold);

        // ─── Subscriber ────────────────────────────────────────────────────
        sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            input_topic,
            rclcpp::QoS(10).reliable(),   // ← RELIABLE تا با rosbag سازگار باشد
            std::bind(&GroundSegmentationROSNode::cloudCallback, this, std::placeholders::_1));

        // ─── Publisher های نهایی ───────────────────────────────────────────
        ground_pub_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ground_cloud",   10);
        obstacle_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/obstacle_cloud", 10);

        // ─── Publisher های میانی برای RViz ────────────────────────────────
        csf_ground_pub_       = this->create_publisher<sensor_msgs::msg::PointCloud2>("/csf/ground",       10);
        csf_obstacle_pub_     = this->create_publisher<sensor_msgs::msg::PointCloud2>("/csf/obstacle",     10);
        ransac1_ground_pub_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ransac1/ground",   10);
        ransac1_obstacle_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ransac1/obstacle", 10);
        ransac2_ground_pub_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ransac2/ground",   10);
        ransac2_obstacle_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ransac2/obstacle", 10);

        // ─── لاگ وضعیت مراحل هنگام راه‌اندازی ────────────────────────────
        RCLCPP_INFO(get_logger(), "Ground segmentation node started");
        RCLCPP_INFO(get_logger(), "  [CSF]          %s", segmentation_.params.enable_csf         ? "ENABLED" : "DISABLED (bypass)");
        RCLCPP_INFO(get_logger(), "  [Voxel]        %s", segmentation_.params.enable_voxel       ? "ENABLED" : "DISABLED (bypass)");
        RCLCPP_INFO(get_logger(), "  [Passthrough]  %s", segmentation_.params.enable_passthrough ? "ENABLED" : "DISABLED (bypass)");
        RCLCPP_INFO(get_logger(), "  [Outlier]      %s", segmentation_.params.enable_outlier      ? "ENABLED" : "DISABLED (bypass)");
        RCLCPP_INFO(get_logger(), "  [RANSAC1]      %s", segmentation_.params.enable_ransac1      ? "ENABLED" : "DISABLED (bypass)");
        RCLCPP_INFO(get_logger(), "  [RANSAC2]      %s", segmentation_.params.enable_ransac2      ? "ENABLED" : "DISABLED (bypass)");
    }

private:
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        // تبدیل ROS message به PCL
        pcl::PointCloud<PointT>::Ptr input_cloud(new pcl::PointCloud<PointT>);
        pcl::fromROSMsg(*msg, *input_cloud);

        // ایجاد ساختارهای خروجی
        // منطق bypass داخل segmentation_.process بر اساس params.enable_* کنترل می‌شود
        SegmentationOutput csf_output;
        SegmentationOutput ransac1_output;
        SegmentationOutput ransac2_output;
        SegmentationOutput final_output;

        // اجرای پردازش (تمام منطق در کلاس GroundSegmentation است)
        segmentation_.process(input_cloud, csf_output, ransac1_output,
                              ransac2_output, final_output);

        // انتشار نتایج میانی و نهایی
        publishClouds(msg, csf_output.ground,    csf_output.obstacle,
                      csf_ground_pub_,    csf_obstacle_pub_);
        publishClouds(msg, ransac1_output.ground, ransac1_output.obstacle,
                      ransac1_ground_pub_, ransac1_obstacle_pub_);
        publishClouds(msg, ransac2_output.ground, ransac2_output.obstacle,
                      ransac2_ground_pub_, ransac2_obstacle_pub_);
        publishClouds(msg, final_output.ground,  final_output.obstacle,
                      ground_pub_,        obstacle_pub_);
    }

    void publishClouds(
        const sensor_msgs::msg::PointCloud2::SharedPtr& header_msg,
        const pcl::PointCloud<PointT>::Ptr& ground,
        const pcl::PointCloud<PointT>::Ptr& obstacle,
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub,
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub)
    {
        ground->width    = ground->points.size();
        ground->height   = 1;
        ground->is_dense = true;

        obstacle->width    = obstacle->points.size();
        obstacle->height   = 1;
        obstacle->is_dense = true;

        sensor_msgs::msg::PointCloud2 g_msg, o_msg;
        pcl::toROSMsg(*ground,   g_msg);
        pcl::toROSMsg(*obstacle, o_msg);

        g_msg.header = header_msg->header;
        o_msg.header = header_msg->header;

        ground_pub->publish(g_msg);
        obstacle_pub->publish(o_msg);
    }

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

// ============================================================
//  Main - فقط راه‌اندازی ROS
// ============================================================
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GroundSegmentationROSNode>());
    rclcpp::shutdown();
    return 0;
}