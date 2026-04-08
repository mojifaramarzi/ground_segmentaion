#include "stages/csf_stage.hpp"

void CSFStage::run(GroundSegmentationNode& node)
{
    node.ground_raw_->clear();
    node.obstacle_csf_->clear();

    CSF csf;
    csf.params.cloth_resolution = 0.4;
    csf.params.rigidness        = 2;
    csf.params.time_step        = 0.65;
    csf.params.class_threshold  = 0.3;
    csf.params.interations      = 500;
    csf.setPointCloud(node.csf_points_);

    std::vector<int> ground_idx, obstacle_idx;
    csf.do_filtering(ground_idx, obstacle_idx);

    for (int i : ground_idx)
        node.ground_raw_->push_back(node.valid_points_[i]);

    for (int i : obstacle_idx)
        node.obstacle_csf_->push_back(node.valid_points_[i]);

    node.publishClouds(node.ground_raw_, node.obstacle_csf_, "CSF");
}
