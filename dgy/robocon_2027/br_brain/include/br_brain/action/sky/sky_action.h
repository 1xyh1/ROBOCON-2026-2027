#pragma once

/*

处理天块 圣物的公共动作


*/




#include "br_brain/action/action.h"
#include "br_brain/action/sky/sky_defs.h"





class SkyAction : public Action 
{
public:

    SkyAction(WorldModel* world_model, SkillLayer* skill_layer, SkyRequire require);

    void Start() override;

    void ResetAction() override;    
    ActionState Execute() override;


    //重置 发送和接收的状态
    void cmd_reset();



private:

    void OnStop() override;






private:

    //抓取动作的要求
    SkyRequire require;


    //此处标记发送和接收状态    world_model中留出对应的变量供读写
    bool cmd_sent = false;
    bool result_rcv = false;



};



