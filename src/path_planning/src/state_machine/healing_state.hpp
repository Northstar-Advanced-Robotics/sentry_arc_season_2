#ifndef HEALING_STATE_H
#define HEALING_STATE_H

#include "state_machine.hpp"
#include "vector2.hpp"

class HealingState : StateMachineState {
public:
    vector2<float> get_desired_position(GameState& state) {
        return state.resupply_zone_pos;
    }
    
    StateMachineState* try_transition(GameState& state) {
        return nullptr;
    }
};

#endif
