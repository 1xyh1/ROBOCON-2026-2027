#include "br_brain/action/earth/earth_action.h"




/*

目前没有位置校准的模块
先写成一个简单的发送消息的模块

后续加入位置校准之后再改为状态机
后续也考虑增加握手协议 确保命令的发送是正常的






*/




EarthAction::EarthAction(WorldModel* world_model, SkillLayer* skill_layer, EarthRequire require)
: Action(world_model), require(require)
{

}



void EarthAction::OnStop()
{
//抓取动作需要停止的特殊行为

    std::cout<<"[EarthAction] onstop hook清理中\n";

    //抓取命令的停止
    this->world_model->earth_cmd_info.need_send = false;
    this->world_model->earth_cmd_info.is_sent = false;

    if(this->world_model->earth_cmd_info.state == ROS2ActionInfo::ActionState::Running)
    {
        this->world_model->earth_cmd_info.need_cancel = true;
        this->world_model->earth_cmd_info.state = ROS2ActionInfo::ActionState::Canceled;
    }
    this->world_model->earth_cmd_info.status_goal = 0;
    this->world_model->earth_cmd_info.running_time = 0;

    std::cout<<"[EarthAction] onstop hook清理完成\n";

}



void EarthAction::ResetAction()
{
    this->world_model->earth_cmd_info.status_goal = this->require.status;
    this->world_model->earth_cmd_info.need_send = true;
    this->world_model->earth_cmd_info.is_sent = false;
    
    if(this->world_model->earth_cmd_info.state == ROS2ActionInfo::ActionState::Running)
    {
        this->world_model->earth_cmd_info.state = ROS2ActionInfo::ActionState::Canceled;
    }
    else this->world_model->earth_cmd_info.state = ROS2ActionInfo::ActionState::Pend;

    this->current_state = ActionState::IDLE;

}






void EarthAction::Start()
{
    
    this->world_model->earth_cmd_info.status_goal = this->require.status;
    this->world_model->earth_cmd_info.need_send = true;
    this->world_model->earth_cmd_info.is_sent = false;
    this->world_model->earth_cmd_info.state = ROS2ActionInfo::ActionState::Pend;


    this->current_state = ActionState::RUNNING;


}



ActionState EarthAction::Execute()
{

    //不需要判断是否发送 由于更新的运行顺序 execute方法后才会调用发送命令函数
    // if(this->world_model->fetch_cmd_info.is_sent == false)
    // {
    //     std::cout<<"[FetchAction] 抓取动作信号未送达服务端 动作失败\n";
    //     this->ResetAction();
    //     return ActionState::FAILED;
    // }

    if(this->world_model->earth_cmd_info.state == ROS2ActionInfo::ActionState::Failed)
    {
        std::cout<<"[EarthAction] 抓取动作failed 动作失败\n";
        this->current_state = ActionState::FAILED;
        return ActionState::FAILED;
    }
    


    if(this->world_model->earth_cmd_info.state == ROS2ActionInfo::ActionState::Success)
    {
        std::cout<<"[EarthAction] 抓取动作完成\n";
        this->current_state = ActionState::DONE;
        return ActionState::DONE;
    }



    return ActionState::RUNNING;

}
