#include "stages/normal_stage.hpp"
#include <pcl/features/normal_3d.h>

void NormalStage::run(GroundSegmentationNode& node)
{
    node.ground_cloud_->clear();
    node.normal_obstacle_->clear();

    if (node.ground_raw_->empty()) return;

    pcl::NormalEstimation<PointT, pcl::Normal> ne;
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);

    ne.setInputCloud(node.ground_raw_);
    ne.setSearchMethod(tree);
    ne.setKSearch(30);
    ne.compute(*normals);

    for (size_t i = 0; i < node.ground_raw_->size(); i++)
    {
        float nz = std::fabs(normals->points[i].normal_z);
        if (nz > 0.85f)
            node.ground_cloud_->push_back(node.ground_raw_->points[i]);
        else
            node.normal_obstacle_->push_back(node.ground_raw_->points[i]);
    }
}
