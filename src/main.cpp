#include "ground_segmentation_node.hpp"
#include "stages/convert_stage.hpp"
#include "stages/csf_stage.hpp"
#include "stages/normal_stage.hpp"
#include "stages/passthrough_stage.hpp"
#include "stages/outlier_stage.hpp"
#include "stages/ransac_stage.hpp"
#include "stages/merge_stage.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<GroundSegmentationNode>();

    ConvertStage    convert;
    CSFStage        csf;
    NormalStage     normal;
    PassThroughStage pass;
    OutlierStage    outlier;
    RansacStage     r1("RANSAC1");
    RansacStage     r2("RANSAC2");
    MergeStage      merge;

    rclcpp::Rate rate(10);

    while (rclcpp::ok())
    {
        rclcpp::spin_some(node);

        if (!node->hasNewMessage()) {
            rate.sleep();
            continue;
        }

        node->resetClouds();

        if (!convert.run(*node))
            continue;

        csf.run(*node);
        normal.run(*node);
        pass.run(*node);
        outlier.run(*node);

        r1.run(*node, node->cloud_clean_,       node->ground_final_,     node->ransac1_obstacle_);
        r2.run(*node, node->ransac1_obstacle_,  node->ground_in_obstacle_, node->ransac2_obstacle_);

        merge.run(*node);
        node->publishClouds(node->ground_final_, node->obstacle_final_, "final");

        rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}
