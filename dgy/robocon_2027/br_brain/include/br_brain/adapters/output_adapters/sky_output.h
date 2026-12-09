#pragma once



/*
抓取动作与ROS2的通信



*/


#include "br_brain/world_model.h"


#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"


#include "sky_block_msgs/action/command.hpp"

using Sky = sky_block_msgs::action::Command;
using GoalHandleSky = rclcpp_action::Client<Sky>::GoalHandle;


class SkyActionAdapter
{
public:
    void Init(rclcpp::Node* node, WorldModel* world_model);
    void Sync();                // 消费 need_send / need_cancel

private:
    void SendGoal(const ROS2ActionInfo::SKY_CMD_INFO& cmd);

    WorldModel* world_model = nullptr;
    rclcpp_action::Client<Sky>::SharedPtr client;
    GoalHandleSky::SharedPtr goal_handle;
    
};




