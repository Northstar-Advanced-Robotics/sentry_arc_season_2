#ifndef FOLLOW_STATE_H
#define FOLLOW_STATE_H

#include "state_machine.hpp"
#include "vector2.hpp"

class FollowState : StateMachineState {
public:
    vector2<float> get_desired_position(GameState& state) {
        return follow_pos != nullptr ? *follow_pos : state.resupply_zone_pos;
    }
    
    StateMachineState* try_transition(GameState& state) {
        return nullptr;
    }

private:
    vector2<float>* follow_pos = nullptr;
};

#endif
