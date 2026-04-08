#include "stages/outlier_stage.hpp"
#include <pcl/filters/radius_outlier_removal.h>

void OutlierStage::run(GroundSegmentationNode& node)
{
    node.cloud_clean_->clear();
    node.outlier_rejected_->clear();

    if (node.cloud_filtered_->empty()) return;

    pcl::RadiusOutlierRemoval<PointT> outrem;
    outrem.setInputCloud(node.cloud_filtered_);
    outrem.setRadiusSearch(0.5);
    outrem.setMinNeighborsInRadius(2);

    outrem.setNegative(false);
    outrem.filter(*node.cloud_clean_);

    outrem.setNegative(true);
    outrem.filter(*node.outlier_rejected_);
}
