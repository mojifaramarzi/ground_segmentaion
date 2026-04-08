#pragma once
#include "ground_segmentation_node.hpp"

class RansacStage
{
public:
    RansacStage(const std::string& label);

    void run(GroundSegmentationNode& node,
             const pcl::PointCloud<PointT>::Ptr& input,
             pcl::PointCloud<PointT>::Ptr& ground_out,
             pcl::PointCloud<PointT>::Ptr& obstacle_out);

private:
    std::string label_;
};
