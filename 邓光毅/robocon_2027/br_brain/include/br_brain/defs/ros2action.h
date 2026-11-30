#pragma once


#include <cstdint>

#include "br_brain/defs/itemtype_def.h"


namespace ROS2ActionInfo
{
    enum class ActionState : uint8_t
    {
        Pend,
        Running,
        Success,
        Canceled,
        Timeout,
        Failed,
    };


    struct FETCH_CMD_INFO
    {
        bool need_send = false;
        bool is_sent = false;

        ItemType item = ItemType::None;

        //机械臂状况...
        //...



        ROS2ActionInfo::ActionState state = ROS2ActionInfo::ActionState::Pend;

        int running_time = 0;

    };


    struct LIFT_CMD_INFO
    {
        bool need_send = false;
        bool is_sent = false;

        uint8_t status_goal = 0;

        ROS2ActionInfo::ActionState state = ROS2ActionInfo::ActionState::Pend;

        int running_time = 0;
    };



    
}




