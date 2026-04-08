#include "stages/passthrough_stage.hpp"
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>

void PassThroughStage::run(GroundSegmentationNode& node)
{
    node.cloud_filtered_->clear();
    node.passthrough_rejected_->clear();

    if (node.ground_cloud_->empty()) return;

    pcl::PointCloud<PointT>::Ptr ds(new pcl::PointCloud<PointT>);
    pcl::VoxelGrid<PointT> voxel;
    voxel.setInputCloud(node.ground_cloud_);
    voxel.setLeafSize(0.05f, 0.05f, 0.02f);
    voxel.filter(*ds);

    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(ds);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(-2.0f, 2.0f);

    pass.setNegative(false);
    pass.filter(*node.cloud_filtered_);

    pass.setNegative(true);
    pass.filter(*node.passthrough_rejected_);
}
