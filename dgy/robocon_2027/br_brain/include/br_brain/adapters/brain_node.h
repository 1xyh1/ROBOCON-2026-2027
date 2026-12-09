#pragma once


#include "rclcpp/rclcpp.hpp"

/*

主控节点




*/



#include "br_brain/assembler.h"


//ROS消息输入
#include "br_brain/adapters/input_adapters/referee_input.h"
#include "br_brain/adapters/input_adapters/sensor_input.h"





//输出到ROS
#include "br_brain/adapters/output_adapters/chassis_output.h"
#include "br_brain/adapters/output_adapters/lift_output.h"
#include "br_brain/adapters/output_adapters/earth_output.h"
#include "br_brain/adapters/output_adapters/sky_output.h"


class BrainNode : public rclcpp::Node
{
public:
    BrainNode();

private:
    void Tick();
    int print_tick = 0;

    std::unique_ptr<WorldModel> world_model;
    std::unique_ptr<SkillLayer> skill_layer;
    std::unique_ptr<ArbitrateLayer> arbitrate_layer;

    SensorInputAdapter    sensor_in;
    RefereeInputAdapter   referee_in;
    // GameStateInputAdapter game_state_in;

    ChassisOutputAdapter  chassis_out;
    EarthActionAdapter    earth_action;
    SkyActionAdapter      sky_action;
    LiftActionAdapter     lift_action;

    rclcpp::TimerBase::SharedPtr timer;
};


