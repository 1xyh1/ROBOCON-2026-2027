#include "br_brain/missions/debug.h"


#include <iostream>





#include "br_brain/action/fetch/fetch_action.h"

#include "br_brain/skills/chassis/skill_chassis.h"





Debug::Debug(WorldModel* world_model, SkillLayer* skill_layer, MissionDetails mission_details) :
Mission(world_model, skill_layer, mission_details) {}





void Debug::Enter()
{
    //测试抓取动作

    FetchRequire fetch_require = {ItemType::Earth};

    this->action_sequnce->AddAction(std::make_unique<FetchAction>(this->world_model, this->skill_layer, fetch_require));

}





void Debug::Stop()
{
    //其余操作待定
    std::cout<<"[调试任务] 调试 任务终止 各机构回归默认安全位(待写)\n";
}


void Debug::Arb_Interrupt()
{
    this->Is_Mission_Normally = false;
}





Mission::MissionStatus Debug::Execute()
{
    if(this->Is_Mission_Normally == false)
    {
        std::cout<<"[调试任务] 调试任务异常出错\n";
        return MissionStatus::Failed;
    }

    SkillChassis* chassis = this->skill_layer->Borrow<SkillChassis>();

    bool result = chassis->Lift(1);
    if(result)
    {
        std::cout<<"[调试任务] 上楼梯完成\n";
        return MissionStatus::Done;
    }

    return MissionStatus::Running;

    // ActionSequenceState state = this->action_sequnce->Execute();

    // switch(state)
    // {
    //     case ActionSequenceState::DONE : 
    //         this->world_model->debug_require = false;
    //         std::cout<<"[调试任务] 调试任务Done\n";
    //         return MissionStatus::Done;
            
    //     case ActionSequenceState::FAILED : 
    //         this->world_model->debug_require = false;
    //         std::cout<<"[调试任务] 调试任务failed\n";
    //         return MissionStatus::Failed;

    //     default : return MissionStatus::Running;
    // }


}
