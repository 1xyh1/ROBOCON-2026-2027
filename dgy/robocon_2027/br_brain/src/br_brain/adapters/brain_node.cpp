#include "br_brain/adapters/brain_node.h"



#include <ament_index_cpp/get_package_share_directory.hpp>





BrainNode::BrainNode() : Node("br_brain_node")
{


    const std::string global_yaml = ament_index_cpp::get_package_share_directory("br_brain") + "/config/global.yaml";
    Assembler::Assemble(this->world_model, this->skill_layer, this->arbitrate_layer, global_yaml);



    this->sensor_in.Init(this, this->world_model.get());
    this->referee_in.Init(this, this->world_model.get());
    this->chassis_out.Init(this);
    this->earth_action.Init(this, this->world_model.get());
    this->sky_action.Init(this, this->world_model.get());
    this->lift_action.Init(this, this->world_model.get());


    


    //100hz 控制节拍
    this->timer = this->create_wall_timer(
        std::chrono::milliseconds(10),
        std::bind(&BrainNode::Tick, this)
    );
    
}




void BrainNode::Tick()
{
    Event ev = referee_in.TakeEvent();
    world_model->UpdatePosition();
    arbitrate_layer->ArbitrateUpdate(ev);

    chassis_out.Publish(*world_model);   // 保持"仲裁后发布"的既有顺序
    earth_action.Sync();
    sky_action.Sync();
    lift_action.Sync();





    //日志打印
    this->print_tick++;
        if(this->print_tick >= 400)
        {
            this->print_tick = 0;
            RCLCPP_INFO(this->get_logger(), "场地: x=%.3f y=%.3f yaw=%.3f | odom: %.3f %.3f %.3f | 修正边: %.3f %.3f %.3f",
                        this->world_model->pose_x,
                        this->world_model->pose_y,
                        this->world_model->pose_yaw,
                        this->world_model->odom_x,
                        this->world_model->odom_y,
                        this->world_model->odom_yaw,
                        this->world_model->corr_x,
                        this->world_model->corr_y,
                        this->world_model->corr_yaw);


            RCLCPP_INFO(this->get_logger(), "雷达 后%.2f 右%.2f 前%.2f 左%.2f",
                        this->world_model->scan_ranges[0],
                        this->world_model->scan_ranges[90],
                        this->world_model->scan_ranges[180],
                        this->world_model->scan_ranges[270]);

        }



}