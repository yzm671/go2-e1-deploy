#pragma once
#include "FSM/FSMState.h"
#include "isaaclab/envs/mdp/actions/joint_actions.h"
#include "isaaclab/envs/mdp/terminations.h"

// Go2 only. All policy state is owned by the FSM thread.
class State_RLBase : public FSMState {
    std::unique_ptr<isaaclab::ManagerBasedRLEnv> env;
    go2check::Clock::time_point next_{};
    bool first_ = true;
    double missed_ms_ = 0;
public:
    State_RLBase(int state_mode, std::string state_string);
    void enter() override { first_ = true; missed_ms_ = 0; }
    void run() override;
    void exit() override {
        // Log after the current frame has been replaced with the passive command.
        if (missed_ms_ > 0) spdlog::error("Velocity scheduler missed its deadline by {:.2f} ms", missed_ms_);
    }
};
REGISTER_FSM(State_RLBase)
