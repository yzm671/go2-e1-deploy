// Modified for the Go2 E1 deployment experiment. See NOTICE.md.
#include "Go2Velocity.h"
#include "unitree_articulation.h"
#include "isaaclab/envs/mdp/observations/observations.h"

State_RLBase::State_RLBase(int mode, std::string name) : FSMState(mode, name) {
    const auto dir = param::parser_policy_dir(param::config["FSM"][name]["policy_dir"].as<std::string>());
    const auto cfg = YAML::LoadFile((dir / "params/deploy.yaml").string());
    const std::vector<int> order{3,0,9,6,4,1,10,7,5,2,11,8};
    if (cfg["joint_ids_map"].as<std::vector<int>>() != order || cfg["step_dt"].as<float>() != .02f)
        throw std::runtime_error("Unexpected Go2 joint order or period");
    for (auto k : {"default_joint_pos", "stiffness", "damping"})
        if (cfg[k].size() != 12) throw std::runtime_error("Invalid Go2 gains or pose");
    auto act = cfg["actions"]["JointPositionAction"];
    if (cfg["actions"].size() != 1 || !act["joint_ids"].IsNull() ||
        act["offset"].size() != 12 || act["scale"].size() != 12 || act["clip"].size() != 12)
        throw std::runtime_error("Invalid Go2 action configuration");
    for (auto row : act["clip"])
        if (row.size()!=2 || row[0].as<float>() > row[1].as<float>()) throw std::runtime_error("Invalid bounds");
    const std::vector<std::pair<std::string,int>> spec{
        {"base_ang_vel",3},{"projected_gravity",3},{"velocity_commands",3},
        {"joint_pos_rel",12},{"joint_vel_rel",12},{"last_action",12}};
    size_t n = 0;
    for (auto term : cfg["observations"]) {
        auto value = term.second;
        if (n >= spec.size() || term.first.as<std::string>() != spec[n].first ||
            value["scale"].size() != spec[n].second || value["history_length"].as<int>() != 1 ||
            value["clip"].size() != 2) throw std::runtime_error("Invalid Go2 observation layout");
        ++n;
    }
    if (n != spec.size()) throw std::runtime_error("Incomplete Go2 observations");
    env = std::make_unique<isaaclab::ManagerBasedRLEnv>(
        cfg, std::make_shared<unitree::BaseArticulation<LowState_t::SharedPtr>>(lowstate));
    env->alg = std::make_unique<isaaclab::OrtRunner>((dir / "exported/policy.onnx").string(), 1);
    if (env->alg->action.size() != 12) throw std::runtime_error("Expected 12 policy outputs");
    // Warm up without publishing or carrying action history into the first step.
    env->reset();
    env->step();
}

void State_RLBase::run() {
    using namespace std::chrono;
    const auto now = go2check::Clock::now();
    const auto period = milliseconds(20);
    if (lowstate->isTimeout()) return;
    const auto& q = lowstate->msg_.imu_state().quaternion();
    if (1 - 2 * (q[1]*q[1] + q[2]*q[2]) < std::cos(1.0) ||
        (lowstate->joystick.LT.pressed && lowstate->joystick.B.on_pressed)) {
        lowstate->fault = true;
        return;
    }
    if (!first_ && now < next_) return;
    if (!first_ && now - next_ >= period) {
        missed_ms_ = duration<double, std::milli>(now - next_).count();
        lowstate->fault = true;
        return;
    }
    try {
        if (first_) env->reset();
        env->step();
        const auto a = env->action_manager->processed_actions();
        const auto& data = env->robot->data;
        if (a.size() != 12 || go2check::Clock::now() >= (first_ ? now : next_) + period)
            throw std::runtime_error("Incomplete or late policy frame");
        for (int i=0; i<12; ++i)
            if (!go2check::in_range(int(data.joint_ids_map[i]), a[i]))
                throw std::runtime_error("Invalid joint target");
        // Commit only after validating all joints, including on re-entry.
        for (int i=0; i<12; ++i) {
            const int j = int(data.joint_ids_map[i]);
            auto& m = lowcmd->msg_.motor_cmd()[j];
            m.kp() = data.joint_stiffness[j];
            m.kd() = data.joint_damping[j];
            m.tau() = m.dq() = 0;
            m.q() = a[i];
        }
        next_ = first_ ? now + period : next_ + period;
        first_ = false;
    } catch (const std::exception& e) {
        lowstate->fault = true;
        spdlog::error("Velocity rejected: {}", e.what());
    }
}
