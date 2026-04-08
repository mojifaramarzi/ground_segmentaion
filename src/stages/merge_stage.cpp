#include "stages/merge_stage.hpp"

void MergeStage::run(GroundSegmentationNode& node)
{
    *node.ground_final_ += *node.ground_in_obstacle_;

    *node.obstacle_final_ += *node.ransac2_obstacle_;
    *node.obstacle_final_ += *node.passthrough_rejected_;
    *node.obstacle_final_ += *node.obstacle_csf_;
    *node.obstacle_final_ += *node.normal_obstacle_;
}
