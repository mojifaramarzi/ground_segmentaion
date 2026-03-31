#include <CSF.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>
#include <cmath>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <unordered_set>

using PointT = pcl::PointXYZ;

class GroundSegmentationNode : public rclcpp::Node
{
public:
    GroundSegmentationNode() : Node("ground_segmentation_node")
    {
        std::string input_topic = "/rslidar_points";
        this->declare_parameter("input_topic", input_topic);
        this->get_parameter("input_topic", input_topic);

        sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            input_topic,
            rclcpp::SensorDataQoS(),
            std::bind(&GroundSegmentationNode::cloudCallback, this, std::placeholders::_1));

        // ---- publisher نهایی ----
        ground_pub_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ground_cloud",   10);
        obstacle_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/obstacle_cloud", 10);

        // ---- publisher های مرحله‌ای برای مقایسه در RViz ----
        csf_ground_pub_       = this->create_publisher<sensor_msgs::msg::PointCloud2>("/csf/ground",       10);
        csf_obstacle_pub_     = this->create_publisher<sensor_msgs::msg::PointCloud2>("/csf/obstacle",     10);
        ransac1_ground_pub_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ransac1/ground",   10);
        ransac1_obstacle_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ransac1/obstacle", 10);
        ransac2_ground_pub_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ransac2/ground",   10);
        ransac2_obstacle_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ransac2/obstacle", 10);

        RCLCPP_INFO(this->get_logger(), "Ground segmentation node started");
    }

private:
    // ============================================================
    //  ۱. تبدیل ROS → PCL و حذف نقاط نامعتبر
    // ============================================================
    bool convertAndFilter(
        const sensor_msgs::msg::PointCloud2::SharedPtr& msg,
        std::vector<PointT>&     valid_points,
        std::vector<csf::Point>& csf_points)
    {
        pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);
        pcl::fromROSMsg(*msg, *cloud);
        if (cloud->empty()) return false;

        for (const auto& p : cloud->points)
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
    //  ۲. اجرای CSF و جداسازی زمین / موانع اولیه
    // ============================================================
    void runCSF(
        const std::vector<PointT>&     valid_points,
        const std::vector<csf::Point>& csf_points,
        pcl::PointCloud<PointT>::Ptr&  ground_raw,
        pcl::PointCloud<PointT>::Ptr&  obstacle_csf)
    {

        CSF csf;
        csf.params.cloth_resolution = 0.4;
        csf.params.rigidness        = 2;
        csf.params.time_step        = 0.65;
        csf.params.class_threshold  = 0.3;
        csf.params.interations      = 500;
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
    //  ۳. فیلتر نرمال: جداسازی دیوارها از نقاط زمین CSF
    // ============================================================
    void applyNormalFilter(
        const pcl::PointCloud<PointT>::Ptr& ground_raw,
        pcl::PointCloud<PointT>::Ptr&       ground_cloud,
        pcl::PointCloud<PointT>::Ptr&       normal_obstacle)
    {
        pcl::NormalEstimation<PointT, pcl::Normal> ne;
        pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
        pcl::search::KdTree<PointT>::Ptr  tree(new pcl::search::KdTree<PointT>);

        ne.setInputCloud(ground_raw);
        ne.setSearchMethod(tree);
        ne.setKSearch(30);
        ne.compute(*normals);

        ground_cloud->reserve(ground_raw->size());

        for (size_t i = 0; i < ground_raw->points.size(); i++)
        {
            float nz = std::fabs(normals->points[i].normal_z);
            if (nz > 0.85f)
                ground_cloud->points.push_back(ground_raw->points[i]);
            else
                normal_obstacle->points.push_back(ground_raw->points[i]);
        }

        RCLCPP_INFO(this->get_logger(),
            "[DEBUG] CSF ground: %zu | after normal: %zu | normal_obstacle: %zu",
            ground_raw->size(), ground_cloud->size(), normal_obstacle->size());
    }

    // ============================================================
    //  ۴. Voxel Downsample
    // ============================================================
    pcl::PointCloud<PointT>::Ptr voxelDownsample(
        const pcl::PointCloud<PointT>::Ptr& input)
    {
        pcl::PointCloud<PointT>::Ptr output(new pcl::PointCloud<PointT>);
        pcl::VoxelGrid<PointT> voxel;
        voxel.setInputCloud(input);
        voxel.setLeafSize(0.05f, 0.05f, 0.02f);
        voxel.filter(*output);
        return output;
    }

    // ============================================================
    //  ۵. PassThrough روی محور z
    // ============================================================
    void applyPassThrough(
        const pcl::PointCloud<PointT>::Ptr& input,
        pcl::PointCloud<PointT>::Ptr&       filtered,
        pcl::PointCloud<PointT>::Ptr&       rejected)
    {
        pcl::PassThrough<PointT> pass;
        pass.setInputCloud(input);
        pass.setFilterFieldName("z");
        pass.setFilterLimits(-2.0f, 2.0f);

        pass.setNegative(false);
        pass.filter(*filtered);

        pass.setNegative(true);
        pass.filter(*rejected);

        RCLCPP_INFO(this->get_logger(),
            "[DEBUG] after voxel: %zu | after passthrough: %zu | passthrough_rejected: %zu",
            input->size(), filtered->size(), rejected->size());
    }

    // ============================================================
    //  ۶. Radius Outlier Removal
    // ============================================================
    void applyRadiusOutlierRemoval(
        const pcl::PointCloud<PointT>::Ptr& input,
        pcl::PointCloud<PointT>::Ptr&       clean,
        pcl::PointCloud<PointT>::Ptr&       rejected)
    {
        pcl::RadiusOutlierRemoval<PointT> outrem;
        outrem.setInputCloud(input);
        outrem.setRadiusSearch(0.5);
        outrem.setMinNeighborsInRadius(2);

        outrem.setNegative(false);
        outrem.filter(*clean);

        outrem.setNegative(true);
        outrem.filter(*rejected);

        RCLCPP_INFO(this->get_logger(),
            "[DEBUG] after outlier removal: %zu | outlier_rejected: %zu",
            clean->size(), rejected->size());
    }

    // ============================================================
    //  ۷. یک مرحله RANSAC صفحه عمودی
    //     خروجی: inliers → ground_out، outliers → obstacle_out
    // ============================================================
    void runRANSAC(
        const pcl::PointCloud<PointT>::Ptr& input,
        pcl::PointCloud<PointT>::Ptr&       ground_out,
        pcl::PointCloud<PointT>::Ptr&       obstacle_out,
        const std::string&                  label)
    {
        pcl::SACSegmentation<PointT>    seg;
        pcl::PointIndices::Ptr          inliers(new pcl::PointIndices);
        pcl::ModelCoefficients::Ptr     coef(new pcl::ModelCoefficients);

        seg.setOptimizeCoefficients(true);
        seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setMaxIterations(600);
        seg.setDistanceThreshold(0.03);
        seg.setAxis(Eigen::Vector3f(0, 0, 1));
        seg.setEpsAngle(10.0 * M_PI / 180.0);
        seg.setInputCloud(input);
        seg.segment(*inliers, *coef);

        RCLCPP_INFO(this->get_logger(),
            "[DEBUG] %s inliers: %zu / %zu",
            label.c_str(), inliers->indices.size(), input->size());

        if (inliers->indices.empty() || coef->values.size() < 4)
        {
            RCLCPP_WARN(this->get_logger(), "%s failed — all input → obstacle", label.c_str());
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
            RCLCPP_WARN(this->get_logger(), "%s plane normal is zero", label.c_str());
            *obstacle_out = *input;
            return;
        }

        RCLCPP_INFO(this->get_logger(),
            "%s plane: [%.3f %.3f %.3f %.3f]", label.c_str(), a, b, c, d);

        ground_out->reserve(input->size());
        obstacle_out->reserve(input->size());

        for (const auto& p : input->points)
        {
            float dist = std::fabs(a*p.x + b*p.y + c*p.z + d) / norm;
            if (dist < 0.04f)
                ground_out->points.push_back(p);
            else
                obstacle_out->points.push_back(p);
        }

        RCLCPP_INFO(this->get_logger(),
            "[DEBUG] %s → ground: %zu | obstacle: %zu",
            label.c_str(), ground_out->size(), obstacle_out->size());
    }

    // ============================================================
    //  ۸. ادغام نهایی زمین و موانع
    // ============================================================
    void mergeClouds(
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

        RCLCPP_INFO(this->get_logger(),
            "[DEBUG] final ground: %zu | final obstacle: %zu",
            ground_final->size(), obstacle_final->size());
    }

    // ============================================================
    //  ۹. Publish — label تعیین می‌کند روی کدام topic منتشر شود
    // ============================================================
    void publishClouds(
        const sensor_msgs::msg::PointCloud2::SharedPtr& header_msg,
        const pcl::PointCloud<PointT>::Ptr& ground,
        const pcl::PointCloud<PointT>::Ptr& obstacle,
        const std::string& label)                         // ← پارامتر واقعی
    {
        // آماده‌سازی ابرنقطه‌ها
        ground->width    = ground->points.size();
        ground->height   = 1;
        ground->is_dense = true;

        obstacle->width    = obstacle->points.size();
        obstacle->height   = 1;
        obstacle->is_dense = true;

        // ساخت پیام ROS
        sensor_msgs::msg::PointCloud2 g_msg, o_msg;
        pcl::toROSMsg(*ground,   g_msg);
        pcl::toROSMsg(*obstacle, o_msg);
        g_msg.header = header_msg->header;
        o_msg.header = header_msg->header;

        // انتشار روی topic مناسب بر اساس label
        if (label == "CSF")
        {
            csf_ground_pub_->publish(g_msg);
            csf_obstacle_pub_->publish(o_msg);
        }
        else if (label == "RANSAC1")
        {
            ransac1_ground_pub_->publish(g_msg);
            ransac1_obstacle_pub_->publish(o_msg);
        }
        else if (label == "RANSAC2")
        {
            ransac2_ground_pub_->publish(g_msg);
            ransac2_obstacle_pub_->publish(o_msg);
        }
        else  // "final"
        {
            ground_pub_->publish(g_msg);
            obstacle_pub_->publish(o_msg);
        }

        RCLCPP_INFO(this->get_logger(), "[%s] Ground: %zu | Obstacle: %zu",
            label.c_str(), ground->size(), obstacle->size());
    }

    // ============================================================
    //  Callback اصلی — فقط هماهنگ‌کننده مراحل
    // ============================================================
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        // ① تبدیل و حذف نقاط نامعتبر
        std::vector<PointT>     valid_points;
        std::vector<csf::Point> csf_points;
        if (!convertAndFilter(msg, valid_points, csf_points)) return;
        pcl::PointCloud<PointT>::Ptr ground_raw  (new pcl::PointCloud<PointT>);
        pcl::PointCloud<PointT>::Ptr obstacle_csf(new pcl::PointCloud<PointT>);
        pcl::PointCloud<PointT>::Ptr ground_final(new pcl::PointCloud<PointT>);
        pcl::PointCloud<PointT>::Ptr ground_cloud   (new pcl::PointCloud<PointT>);
        pcl::PointCloud<PointT>::Ptr normal_obstacle(new pcl::PointCloud<PointT>);
        pcl::PointCloud<PointT>::Ptr cloud_filtered      (new pcl::PointCloud<PointT>);
        pcl::PointCloud<PointT>::Ptr passthrough_rejected(new pcl::PointCloud<PointT>);
        pcl::PointCloud<PointT>::Ptr cloud_clean     (new pcl::PointCloud<PointT>);
        pcl::PointCloud<PointT>::Ptr outlier_rejected(new pcl::PointCloud<PointT>);
        pcl::PointCloud<PointT>::Ptr ransac1_obstacle(new pcl::PointCloud<PointT>);
        pcl::PointCloud<PointT>::Ptr ground_in_obstacle(new pcl::PointCloud<PointT>);
        pcl::PointCloud<PointT>::Ptr ransac2_obstacle  (new pcl::PointCloud<PointT>);
        
        // ② CSF

        runCSF(valid_points, csf_points, ground_raw, obstacle_csf);
        publishClouds(msg, ground_raw, obstacle_csf, "CSF");        // ← نمایش نتیجه CSF

        
        if (ground_raw->empty())
        {
            RCLCPP_WARN(this->get_logger(), "ground_raw is empty after CSF");
            publishClouds(msg, ground_final, obstacle_csf, "final");
            return;
        }

        // ③ فیلتر نرمال

        applyNormalFilter(ground_raw, ground_cloud, normal_obstacle);

        if (ground_cloud->empty())
        {
            RCLCPP_WARN(this->get_logger(), "ground_cloud is empty after normal filter");
            *obstacle_csf += *normal_obstacle;
            publishClouds(msg, ground_final, obstacle_csf, "final");
            return;
        }

        // ④ Voxel Downsample
        pcl::PointCloud<PointT>::Ptr cloud_ds = voxelDownsample(ground_cloud);

        // ⑤ PassThrough

        applyPassThrough(cloud_ds, cloud_filtered, passthrough_rejected);

        if (cloud_filtered->empty())
        {
            RCLCPP_WARN(this->get_logger(), "cloud_filtered is empty — publishing CSF result");
            ground_final = ground_cloud;
            *obstacle_csf += *normal_obstacle;
            *obstacle_csf += *passthrough_rejected;
            publishClouds(msg, ground_final, obstacle_csf, "final");
            return;
        }

        // ⑥ Radius Outlier Removal

        applyRadiusOutlierRemoval(cloud_filtered, cloud_clean, outlier_rejected);

        if (cloud_clean->empty())
        {
            RCLCPP_WARN(this->get_logger(), "cloud_clean is empty — publishing CSF result");
            ground_final = ground_cloud;
            *obstacle_csf += *normal_obstacle;
            *obstacle_csf += *passthrough_rejected;
            *obstacle_csf += *outlier_rejected;
            publishClouds(msg, ground_final, obstacle_csf, "final");
            return;
        }

        // ⑦ RANSAC اول

        runRANSAC(cloud_clean, ground_final, ransac1_obstacle, "RANSAC1");
        publishClouds(msg, ground_final, ransac1_obstacle, "RANSAC1");  // ← نمایش نتیجه RANSAC1

        // ⑧ RANSAC دوم

        if (!ransac1_obstacle->empty())
            runRANSAC(ransac1_obstacle, ground_in_obstacle, ransac2_obstacle, "RANSAC2");

        publishClouds(msg, ground_in_obstacle, ransac2_obstacle, "RANSAC2"); // ← نمایش نتیجه RANSAC2

        // ⑨ ادغام نهایی
        mergeClouds(ground_final, ransac2_obstacle,
                    ground_in_obstacle, passthrough_rejected,
                    obstacle_csf, normal_obstacle);

        // ⑩ Publish نهایی
        publishClouds(msg, ground_final, ransac2_obstacle, "final");
    }

    // ============================================================
    //  اعضای کلاس
    // ============================================================
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;

    // topic های نهایی
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;

    // topic های مرحله‌ای (برای مقایسه در RViz)
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr csf_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr csf_obstacle_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac1_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac1_obstacle_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac2_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac2_obstacle_pub_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GroundSegmentationNode>());
    rclcpp::shutdown();
    return 0;
}
