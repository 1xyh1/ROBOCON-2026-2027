#pragma once

/*

处理抓取动作 抓取地块 


*/




#include "br_brain/action/action.h"
#include "br_brain/action/earth/earth_defs.h"





class EarthAction : public Action 
{
public:

    EarthAction(WorldModel* world_model, SkillLayer* skill_layer, EarthRequire require);

    void Start() override;

    void ResetAction() override;    
    ActionState Execute() override;


    //重置 发送和接收的状态
    void cmd_reset();



private:

    void OnStop() override;






private:

    //抓取动作的要求
    EarthRequire require;


    //此处标记发送和接收状态    world_model中留出对应的变量供读写
    bool cmd_sent = false;
    bool result_rcv = false;



};



