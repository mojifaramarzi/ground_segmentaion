#include "stages/ransac_stage.hpp"
#include <pcl/segmentation/sac_segmentation.h>

RansacStage::RansacStage(const std::string& label)
    : label_(label)
{}

void RansacStage::run(
    GroundSegmentationNode& node,
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr& ground_out,
    pcl::PointCloud<PointT>::Ptr& obstacle_out)
{
    ground_out->clear();
    obstacle_out->clear();

    if (input->empty()) return;

    pcl::SACSegmentation<PointT> seg;
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coef(new pcl::ModelCoefficients);

    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(600);
    seg.setDistanceThreshold(0.03);
    seg.setAxis(Eigen::Vector3f(0, 0, 1));
    seg.setEpsAngle(10.0 * M_PI / 180.0);
    seg.setInputCloud(input);
    seg.segment(*inliers, *coef);

    if (inliers->indices.empty()) {
        *obstacle_out = *input;
        return;
    }

    float a = coef->values[0];
    float b = coef->values[1];
    float c = coef->values[2];
    float d = coef->values[3];
    float norm = std::sqrt(a*a + b*b + c*c);

    for (const auto& p : input->points)
    {
        float dist = std::fabs(a*p.x + b*p.y + c*p.z + d) / norm;
        if (dist < 0.04f)
            ground_out->push_back(p);
        else
            obstacle_out->push_back(p);
    }

    node.publishClouds(ground_out, obstacle_out, label_);
}
