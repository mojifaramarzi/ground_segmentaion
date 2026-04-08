#include "stages/convert_stage.hpp"
#include <pcl_conversions/pcl_conversions.h>

bool ConvertStage::run(GroundSegmentationNode& node)
{
    if (!node.last_msg_) return false;

    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);
    pcl::fromROSMsg(*node.last_msg_, *cloud);
    if (cloud->empty()) return false;

    node.valid_points_.clear();
    node.csf_points_.clear();

    for (const auto& p : cloud->points)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            continue;

        node.valid_points_.push_back(p);

        csf::Point pt;
        pt.x = p.x;
        pt.y = p.y;
        pt.z = -p.z;
        node.csf_points_.push_back(pt);
    }

    return !node.csf_points_.empty();
}
