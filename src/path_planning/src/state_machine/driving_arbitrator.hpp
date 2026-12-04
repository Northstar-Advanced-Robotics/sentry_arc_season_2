#ifndef DRIVING_ARBITRATOR_HPP
#define DRIVING_ARBITRATOR_HPP

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string_view>
#include <vector>

#include "vector2.hpp"
#include "game_state.hpp"

enum class TacticStatus : uint8_t {
    Running,
    Succeeded,
    Failed
};

enum class PriorityBucket : uint8_t {
    Survival = 0,
    PointDefense = 1,
    ObjectiveSupport = 2
};

struct TacticResult {
    TacticStatus status = TacticStatus::Running;
    std::optional<vector2<float>> target_position;
};

class DrivingTactic {
public:
    virtual ~DrivingTactic() = default;

    virtual std::string_view tacticName() const = 0;
    virtual PriorityBucket priorityBucket() const = 0;

    virtual double evaluateUtility(const GameState& game_state) const = 0;

    virtual void onEnter(GameState& game_state) {}
    virtual TacticResult update(GameState& game_state, double delta_time_seconds) = 0;
    virtual void onExit(GameState& game_state) {}
};

struct ArbitratorConfig {
    std::chrono::milliseconds minimum_commit_duration{1200};
    double active_tactic_hysteresis_bonus = 0.15;
    double urgent_bucket_preemption_threshold = 0.50;
};

class DrivingArbitrator {
public:
    explicit DrivingArbitrator(std::vector<std::unique_ptr<DrivingTactic>> registered_tactics, ArbitratorConfig config = {})
        : registered_tactics_(std::move(registered_tactics)),
          config_(config) {}

    TacticResult step(GameState game_state, double delta_time_seconds) {
        const auto current_time = std::chrono::steady_clock::now();
        DrivingTactic* selected_tactic = chooseNextTactic(game_state, current_time);

        if (selected_tactic != current_tactic_) {
            if (current_tactic_ != nullptr) { current_tactic_->onExit(game_state); }

            current_tactic_ = selected_tactic;
            last_tactic_switch_at_ = current_time;
            if (current_tactic_ != nullptr) { current_tactic_->onEnter(game_state); }
        }

        if (current_tactic_ == nullptr) { return TacticResult{TacticStatus::Failed, std::nullopt}; }

        TacticResult result = current_tactic_->update(game_state, delta_time_seconds);
        if (result.status != TacticStatus::Running) {
            current_tactic_->onExit(game_state);
            current_tactic_ = nullptr;
        }

        return result;
    }

private:
    DrivingTactic* chooseNextTactic(const GameState game_state, std::chrono::steady_clock::time_point current_time) const {
        const bool within_commit_window = current_tactic_ != nullptr && (current_time - last_tactic_switch_at_) < config_.minimum_commit_duration;

        if (within_commit_window) {
            for (const auto& candidate_ptr : registered_tactics_) {
                DrivingTactic* candidate = candidate_ptr.get();
                if (candidate->priorityBucket() < current_tactic_->priorityBucket() && candidate->evaluateUtility(game_state) >= config_.urgent_bucket_preemption_threshold) {
                    return candidate;
                }
            }

            return current_tactic_;
        }

        DrivingTactic* best_tactic = nullptr;
        PriorityBucket best_bucket = PriorityBucket::ObjectiveSupport;
        double best_score = 0.0;

        for (const auto& candidate_ptr : registered_tactics_) {
            DrivingTactic* candidate = candidate_ptr.get();
            double utility_score = candidate->evaluateUtility(game_state);
            if (utility_score <= 0.0) { continue; }

            if (candidate == current_tactic_) { utility_score += config_.active_tactic_hysteresis_bonus; }

            const bool is_better_bucket = best_tactic == nullptr || candidate->priorityBucket() < best_bucket;
            const bool is_same_bucket_higher_score = best_tactic != nullptr && candidate->priorityBucket() == best_bucket && utility_score > best_score;

            if (is_better_bucket || is_same_bucket_higher_score) {
                best_tactic = candidate;
                best_bucket = candidate->priorityBucket();
                best_score = utility_score;
            }
        }

        return best_tactic;
    }

    std::vector<std::unique_ptr<DrivingTactic>> registered_tactics_;
    ArbitratorConfig config_;
    DrivingTactic* current_tactic_ = nullptr;
    std::chrono::steady_clock::time_point last_tactic_switch_at_{};
};

#endif
