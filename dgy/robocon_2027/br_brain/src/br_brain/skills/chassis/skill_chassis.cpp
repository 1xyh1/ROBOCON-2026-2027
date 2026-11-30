#include "br_brain/skills/chassis/skill_chassis.h"

#include <cmath>




SkillChassis::SkillChassis(WorldModel* world_model) : Skill(world_model) 
{
    this->path_planner = std::make_unique<PathPlanner>(world_model);
    this->path_planner->InflateMap();

    this->current_point = 0;
    this->is_path_planned = false;




    //上下楼梯状态机初始化
    //上楼梯: 全up -> 前up -> 后up  每个步骤之后前进一段距离
    size_t id = 0;

    using SR = FSM<LiftState>::StateResult;
    FSM<LiftState>::StateNode lift_node;
    LiftState Up_0 = {id++, 3};
    LiftState Up_1 = {id++, 3};

    LiftState Up_2 = {id++, 1};
    LiftState Up_3 = {id++, 1};

    LiftState Up_4 = {id++, 2};
    LiftState Up_5 = {id++, 2};

    //记录上楼梯的第一个状态;
    this->up_first = Up_0;

    //第一阶段
    lift_node.onEnter = [Up_0, this]()
    { 
        std::cout<<"[LiftFSM] 执行上阶梯 状态: 0"<<Up_0.status_goal<<"\n";
        ROS2ActionInfo::LIFT_CMD_INFO& cmd_info = this->world_model->lift_cmd_info;
        //如果没有发送需求并且没有发送过 标记为需要发送
        if(!cmd_info.need_send && !cmd_info.is_sent)
        {
            cmd_info.need_send = true;
            cmd_info.status_goal = Up_0.status_goal;
        } 
    };
    lift_node.onUpdate = [Up_0, this]()
    {
        if(this->world_model->lift_cmd_info.state == ROS2ActionInfo::ActionState::Success)
        {
            this->ResetLiftInfo();
            return SR::DONE;
        }
        if(this->world_model->lift_cmd_info.state == ROS2ActionInfo::ActionState::Failed)
        {
            this->ResetLiftInfo();
            return SR::FAILED;
        } 

        return SR::RUNNING;
    };
    this->lift_up_fsm.AddState(Up_0, lift_node);
    lift_node.onEnter = [Up_1](){ std::cout<<"[LiftFSM] 执行上阶梯 状态: 1"<<Up_1.status_goal<<"\n";};
    lift_node.onUpdate = [this]()
    {
        if(this->MoveFoward()) return SR::DONE;
        return SR::RUNNING;
    };
    this->lift_up_fsm.AddState(Up_1, lift_node);
    this->lift_up_fsm.AddTransition(Up_0, SR::DONE, Up_1);


    //第二阶段
    lift_node.onEnter = [Up_2, this]()
    { 
        std::cout<<"[LiftFSM] 执行上阶梯 状态: 2"<<Up_2.status_goal<<"\n";
        ROS2ActionInfo::LIFT_CMD_INFO& cmd_info = this->world_model->lift_cmd_info;
        //如果没有发送需求并且没有发送过 标记为需要发送
        if(!cmd_info.need_send && !cmd_info.is_sent)
        {
            cmd_info.need_send = true;
            cmd_info.status_goal = Up_2.status_goal;
        } 
    };
    lift_node.onUpdate = [Up_2, this]()
    {
        if(this->world_model->lift_cmd_info.state == ROS2ActionInfo::ActionState::Success)
        {
            this->ResetLiftInfo();
            return SR::DONE;
        }
        if(this->world_model->lift_cmd_info.state == ROS2ActionInfo::ActionState::Failed)
        {
            this->ResetLiftInfo();
            return SR::FAILED;
        } 
        return SR::RUNNING;
    };
    this->lift_up_fsm.AddState(Up_2, lift_node);
    lift_node.onEnter = [Up_3](){ std::cout<<"[LiftFSM] 执行上阶梯 状态: 3"<<Up_3.status_goal<<"\n";};
    lift_node.onUpdate = [this]()
    {
        if(this->MoveFoward()) return SR::DONE;
        return SR::RUNNING;
    };
    this->lift_up_fsm.AddState(Up_3, lift_node);
    this->lift_up_fsm.AddTransition(Up_2, SR::DONE, Up_3);



    //第三阶段
    lift_node.onEnter = [Up_4, this]()
    { 
        std::cout<<"[LiftFSM] 执行上阶梯 状态: 4"<<Up_4.status_goal<<"\n";
        ROS2ActionInfo::LIFT_CMD_INFO& cmd_info = this->world_model->lift_cmd_info;
        //如果没有发送需求并且没有发送过 标记为需要发送
        if(!cmd_info.need_send && !cmd_info.is_sent)
        {
            cmd_info.need_send = true;
            cmd_info.status_goal = Up_4.status_goal;
        } 
    };
    lift_node.onUpdate = [Up_4, this]()
    {
        if(this->world_model->lift_cmd_info.state == ROS2ActionInfo::ActionState::Success)
        {
            this->ResetLiftInfo();
            return SR::DONE;
        }
        if(this->world_model->lift_cmd_info.state == ROS2ActionInfo::ActionState::Failed)
        {
            this->ResetLiftInfo();
            return SR::FAILED;
        } 
        return SR::RUNNING;
    };
    this->lift_up_fsm.AddState(Up_4, lift_node);
    lift_node.onEnter = [Up_5](){ std::cout<<"[LiftFSM] 执行上阶梯 状态: 5"<<Up_5.status_goal<<"\n";};
    lift_node.onUpdate = [this]()
    {
        if(this->MoveFoward()) return SR::DONE;
        return SR::RUNNING;
    };
    this->lift_up_fsm.AddState(Up_5, lift_node);
    this->lift_up_fsm.AddTransition(Up_4, SR::DONE, Up_5);

    this->lift_up_fsm.AddTransition(Up_1, SR::DONE, Up_2);
    this->lift_up_fsm.AddTransition(Up_3, SR::DONE, Up_4);
    this->up_final = Up_5;






}




//导航到目标点
bool SkillChassis::NavigateTo(double target_x, double target_y)
{

    bool need_plan = false;

    

    //目标点变了就要重新规划
    if(this->is_path_planned && (target_x != this->last_target_x || target_y != this->last_target_y))
    {
        this->is_path_planned = false;
        need_plan = true;
    }


    //世界动态地图障碍改变也要更新 然后判断原规划的路线在新地图下是否合法 否则重新规划
    if(this->last_dyn_version != this->world_model->dyn_version)
    {
        this->last_dyn_version = this->world_model->dyn_version;
        this->path_planner->InflateMap();

        //注意 这边没有路径合法时 考虑当地图更新后有更优的路径

        if(this->is_path_planned)
        {
            //如果已经规划过路径 并且更新障碍后不合法 则标记为未规划好路径
            if(!this->path_planner->IsPathValid())
            {
                std::cout<<"[底盘] 路径被动态障碍截断 重规划\n";
                this->is_path_planned = false;
            }

        }

    }

    //如果没有规划过路径 那么需要规划路径
    if(!this->is_path_planned)
    {
        need_plan = true;
    }



    if(need_plan && !this->is_path_planned)
    {
        double nx = this->world_model->pose_x;
        double ny = this->world_model->pose_y;

        if(this->path_planner->PlanPath_AStar(nx, ny, target_x, target_y))
        {
            this->path_planner->SimplifyPath();
            this->is_path_planned = true;
            this->nopath_cnt = 0;
            this->current_point = 0;

            this->last_target_x = target_x;
            this->last_target_y = target_y;

        }
        else
        {
            //其当前没有可行路径

            this->nopath_cnt++;
            
            //如果300个周期即3秒没有规划好路径 则再次输出日志
            if(this->nopath_cnt >= 300)
            {
                this->nopath_cnt = 0;
                std::cout<<"[底盘] 暂无可行路径 停下等待\n";
            }
            
            //this->path_planner->DumpDebugPgm(this->path_planner->out_path, "/home/dgydgy/draft/dyn.pgm");
        }
    }

    if(!this->is_path_planned)
    {
        this->Stop();
        return false;
    }

    //当前需要去往的点
    double now_tx = this->path_planner->out_path[this->current_point].first;
    double now_ty = this->path_planner->out_path[this->current_point].second;

    if(this->GoToPoint(now_tx, now_ty))
    {
        this->current_point++;
        if(this->current_point >= this->path_planner->out_path.size())
        {
            this->last_target_x = -10.0;
            this->last_target_y = -10.0;
            return true;
        }
    }
    
    

    return false;

}



bool SkillChassis::GoToPoint(double target_x, double target_y)
{
    //命令 到达某一点 暂时先随便写
    


    //极坐标系下 仅V 与 偏航角
    const double dx = target_x - this->world_model->pose_x;
    const double dy = target_y - this->world_model->pose_y;
    const double dist = std::sqrt(dx * dx + dy * dy);

    const double ARRIVE_DIST = 0.10;        //m 到达阈值 仿真里程计精度以内
    if(dist < ARRIVE_DIST)
    {
        this->Stop();
        return true;
    }

    //期望朝向 误差归一化到[-π, π]
    const double target_yaw = std::atan2(dy, dx);
    double yaw_err = target_yaw - this->world_model->pose_yaw;
    while(yaw_err >  M_PI) yaw_err -= 2.0 * M_PI;
    while(yaw_err < -M_PI) yaw_err += 2.0 * M_PI;



    //P比例控制 误差越大输出越大
    const double KP_V = 1.5;        //  m/s 每1m距离
    const double KP_W = 2.0;        //  rad/s 每1rad朝向误差
    const double V_MAX = 0.3;      //  m/s 仿真测试限速
    const double W_MAX = 1.2;       //  rad/s 角速度限速

    double v = KP_V * dist;
    double w = KP_W * yaw_err;


    if(v >  V_MAX) v =  V_MAX;      //限幅
    if(w >  W_MAX) w =  W_MAX;
    if(w < -W_MAX) w = -W_MAX;

    //朝向偏差太大时先原地转向 避免画大弧线冲过去
    if(std::fabs(yaw_err) > 0.4) v = 0.0;




    //先判断要不要刹停
    //刹停的时候只禁止前进 允许旋转
    
    if(this->Reflex_StopForwardVel())
    {
        v = 0;
    }







    this->world_model->cmd_v = v;
    this->world_model->cmd_w = w;

    return false;


}





bool SkillChassis::TurnTo(double target_yaw)
{

    double yaw_err = target_yaw - this->world_model->pose_yaw;
    while(yaw_err >  M_PI) yaw_err -= 2.0 * M_PI;
    while(yaw_err < -M_PI) yaw_err += 2.0 * M_PI;

    const double ARRIVE_YAW = 0.1;
    if(std::fabs(yaw_err) <= ARRIVE_YAW)
    {
        this->Stop();
        return true;
    }

    const double KP_W = 2.0;        //  rad/s 每1rad朝向误差
    const double W_MAX = 1.2;       //  rad/s 角速度限速
    double w = KP_W * yaw_err;
    if(w >  W_MAX) w =  W_MAX;
    if(w < -W_MAX) w = -W_MAX;

    this->world_model->cmd_v = 0.0;
    this->world_model->cmd_w = w;
    return false;
}




bool SkillChassis::MoveFoward()
{
    this->world_model->cmd_v = 0.5;
    this->world_model->cmd_w = 0.0;
    this->move_foward_cnt++;

    if(this->move_foward_cnt >= SkillChassis::MOVE_FOWARD_LIMIT)
    {
        this->world_model->cmd_v = 0.0;
        this->move_foward_cnt = 0;
        return true;
    }

    return false;
}







//上下楼梯
bool SkillChassis::Lift(bool upward)
{
    using SR = FSM<LiftState>::StateResult; 

    if(upward)
    {
        if(!this->is_lifting)
        {
            if(this->lift_up_fsm.Start(this->up_first))
            this->is_lifting = true;
        }

        LiftState before = this->lift_up_fsm.GetCurrentState();
        SR result = this->lift_up_fsm.Execute();

        if(result == SR::FAILED)
        {
            std::cout<<"[Lift] Lift失败 未知错误\n";
            return false;
        }

        if(result == SR::DONE && before.id == this->up_final.id)
        {
            //当最后一个状态也完成时 动作完成
            std::cout<<"[Lift] Lift上楼成功\n";
            this->FinishLift();
            return true;
        }

        return false;
    }


    return true;
}



void SkillChassis::ResetLiftInfo()
{
    

    this->world_model->lift_cmd_info.is_sent = false;
    this->world_model->lift_cmd_info.need_send = false;
    this->world_model->lift_cmd_info.status_goal = 0;
    this->world_model->lift_cmd_info.state = ROS2ActionInfo::ActionState::Pend;
    this->world_model->lift_cmd_info.running_time = 0;

}


void SkillChassis::FinishLift()
{
    this->Stop();
    this->lift_up_fsm.Stop();
    this->is_lifting = false;
    this->move_foward_cnt = 0;
    
    this->ResetLiftInfo();

}




void SkillChassis::Stop()
{
    this->world_model->cmd_v = 0;
    this->world_model->cmd_w = 0;
    this->FinishLift();

}


//反射层急刹函数实现 
bool SkillChassis::Reflex_StopForwardVel()
{
    static constexpr double REFLEX_FRONT_ANGLE = 0;      //正前方对应的波束角度 以实测校准为准
    static constexpr double REFLEX_HALF_ANGLE  = 5.0; //扇区半宽 ±5°
    static constexpr double REFLEX_STOP_DIST   = 0.1;       //m 刹停阈值(雷达到障碍)

    //若无雷达数据 则按照雷达默认值无穷大判断

    const double d = this->world_model->MinRangeInSector(REFLEX_FRONT_ANGLE, REFLEX_HALF_ANGLE);
    if(d < REFLEX_STOP_DIST)
    {

        if(!this->reflex_stopped)
        {
            std::cout << "[技能:底盘] 反射刹停 最近障碍 " << d << " m\n";
            this->reflex_stopped = true;
        }

        return true;
        
    }

    if(this->reflex_stopped)
    {
        std::cout << "[技能:底盘] 刹停解除 恢复运动\n";
        this->reflex_stopped = false;
    }

    return false;


}


