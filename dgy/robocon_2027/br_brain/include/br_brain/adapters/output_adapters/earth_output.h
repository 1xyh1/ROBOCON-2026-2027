#pragma once



/*
抓取动作与ROS2的通信



*/


#include "br_brain/world_model.h"


#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"


#include "earth_block_msgs/action/command.hpp"

using Earth = earth_block_msgs::action::Command;
using GoalHandleEarth = rclcpp_action::Client<Earth>::GoalHandle;


class EarthActionAdapter
{
public:
    void Init(rclcpp::Node* node, WorldModel* world_model);
    void Sync();                // 消费 need_send / need_cancel

private:
    void SendGoal(const ROS2ActionInfo::EARTH_CMD_INFO& cmd);

    WorldModel* world_model = nullptr;
    rclcpp_action::Client<Earth>::SharedPtr client;
    GoalHandleEarth::SharedPtr goal_handle;
    
};




