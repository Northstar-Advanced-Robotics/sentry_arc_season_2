#ifndef RETREAT_AND_HEAL_TACTIC_HPP
#define RETREAT_AND_HEAL_TACTIC_HPP

#include <cmath>
#include <string_view>

#include "driving_arbitrator.hpp"
#include "game_state.hpp"
#include "location_dictionary.hpp"

class RetreatAndHealTactic final : public DrivingTactic {
public:
    std::string_view tacticName() const override { return "RetreatAndHeal"; }
    PriorityBucket priorityBucket() const override { return PriorityBucket::Survival; }

    double evaluateUtility(const GameState& game_state) const override {
        double one_minus_health_percentage = 1 - (game_state.current_health / (double)game_state.max_health);
        return (one_minus_health_percentage * one_minus_health_percentage) * 4;
    }

    TacticResult update(GameState& game_state, double delta_time_seconds) override {
        if (game_state.current_health == game_state.max_health) {
            return TacticResult {
                TacticStatus::Succeeded,
                std::nullopt
            };
        }

        return TacticResult {
            TacticStatus::Running,
            HEAL_POS(game_state.red_team)
        };
    }
};

#endif
