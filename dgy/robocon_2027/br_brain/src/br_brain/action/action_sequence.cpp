#include "br_brain/action/action_sequence.h"



ActionSequence::ActionSequence() {}


void ActionSequence::StopActions()
{
    for(auto& action : this->actions)
    {
        action->StopAction();
    }
}



//需要传入动作的智能指针
void ActionSequence::AddAction(std::unique_ptr<Action> action)
{
    //将动作指针转移
    if(action)
    {
        this->actions.push_back(std::move(action)); 
        this->actions_size++;

    }
    else
    {
        std::cout<<"[ActionSequence] 动作注册出现错误\n";
        return;
    }
}



ActionSequenceState ActionSequence::Execute()
{
    // 如果没有任何动作 返回failed
    if(this->actions_size == 0)
    {
        std::cout<<"[ActionSequence] 没有任何Action注册\n";
        return ActionSequenceState::FAILED;
    } 

    if(!this->started)
    {
        this->actions[this->index]->Start();
        this->started = true;
        // std::cout<<"[Action] 动作开始\n";
    }

    
    ActionState state = this->actions[this->index]->Execute();

    if(state == ActionState::DONE)
    {
        this->index++;
        this->started = false;

        if(this->index >= this->actions_size)
        {
            finished = true;
            std::cout<<"[ActionSequence] 动作链全部结束\n";
            return ActionSequenceState::DONE;
        }
    }
    else if(state == ActionState::FAILED)
    {
        this->failed = true;
        std::cout<<"[ActionSequence] 动作失败\n";

        //暂时没有决定好失败之后要做什么
        return ActionSequenceState::FAILED;
    }

    return ActionSequenceState::RUNNING;


}






