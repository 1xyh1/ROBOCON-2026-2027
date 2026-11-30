#pragma once


#include <cstdint>
#include <cmath>


struct LiftState
{
    size_t id = 0;

    uint8_t status_goal = 0;


    bool operator<(const LiftState& other) const {return this->id < other.id; }

};


