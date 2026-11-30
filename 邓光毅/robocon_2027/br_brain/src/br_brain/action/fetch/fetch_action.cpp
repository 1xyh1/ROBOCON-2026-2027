#include "br_brain/action/fetch/fetch_action.h"




/*

目前没有位置校准的模块
先写成一个简单的发送消息的模块

后续加入位置校准之后再改为状态机
后续也考虑增加握手协议 确保命令的发送是正常的






*/




FetchAction::FetchAction(WorldModel* world_model, SkillLayer* skill_layer, FetchRequire require)
: Action(world_model), require(require)
{

}



void FetchAction::ResetAction()
{
    this->world_model->fetch_cmd_info.need_send = false;
    this->world_model->fetch_cmd_info.is_sent = false;
    this->world_model->fetch_cmd_info.state = ROS2ActionInfo::ActionState::Pend;
    this->world_model->fetch_cmd_info.item = ItemType::None;
    this->world_model->fetch_cmd_info.running_time = 0;
    
}







void FetchAction::Start()
{
    
    this->world_model->fetch_cmd_info.item = this->require.item;
    this->world_model->fetch_cmd_info.need_send = true;
    this->world_model->fetch_cmd_info.is_sent = false;


}



ActionState FetchAction::Execute()
{

    //不需要判断是否发送 由于更新的运行顺序 execute方法后才会调用发送命令函数
    // if(this->world_model->fetch_cmd_info.is_sent == false)
    // {
    //     std::cout<<"[FetchAction] 抓取动作信号未送达服务端 动作失败\n";
    //     this->ResetAction();
    //     return ActionState::FAILED;
    // }

    if(this->world_model->fetch_cmd_info.state == ROS2ActionInfo::ActionState::Failed)
    {
        std::cout<<"[FetchAction] 抓取动作failed 动作失败\n";
        this->ResetAction();
        return ActionState::FAILED;
    }
    


    if(this->world_model->fetch_cmd_info.state == ROS2ActionInfo::ActionState::Success)
    {
        std::cout<<"[FetchAction] 抓取动作完成\n";
        this->ResetAction();
        return ActionState::DONE;
    }



    return ActionState::RUNNING;

}
