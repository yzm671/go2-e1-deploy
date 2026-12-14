// Modified for the Go2 E1 deployment experiment. See NOTICE.md.
#include "FSM/CtrlFSM.h"
#include "FSM/State_Passive.h"
#include "FSM/State_FixStand.h"
#include "Go2Velocity.h"
#include <atomic>
#include <csignal>
#ifdef GO2_LOOPBACK
#include "sim/Loopback.h"
#else
#include <net/if.h>
#endif

std::unique_ptr<LowCmd_t> FSMState::lowcmd = nullptr;
std::shared_ptr<LowState_t> FSMState::lowstate = nullptr;
std::shared_ptr<Keyboard> FSMState::keyboard = nullptr;
static volatile std::sig_atomic_t stopped = 0;

int main(int argc, char** argv) try {
#ifdef GO2_LOOPBACK
    if (argc != 3) throw std::runtime_error("Expected config.yaml and policy directory");
    param::config = YAML::LoadFile(argv[1]);
    param::config["FSM"]["Velocity"]["policy_dir"] = std::filesystem::absolute(argv[2]).string();
    sandbox::init();
    const std::string state = sandbox::state, command = sandbox::command;
#else
    auto vm = param::helper(argc, argv);
    const auto iface = vm["network"].as<std::string>();
    if (iface.empty() || iface == "lo" || !if_nametoindex(iface.c_str()))
        throw std::runtime_error("Specify the verified Go2 interface with --network. For simulation use go2_loopback.");
    if (!param::config["FSM"]["Velocity"]["policy_dir"])
        throw std::runtime_error("Cannot locate Go2 configuration. Build in deploy/robots/go2/build.");
    unitree::robot::ChannelFactory::Instance()->Init(0, iface);
    const std::string state = "rt/lowstate", command = "rt/lowcmd";
#endif
    std::signal(SIGINT, [](int){ stopped = 1; });
    std::signal(SIGTERM, [](int){ stopped = 1; });
    FSMState::lowstate = std::make_shared<LowState_t>(state);
    FSMState::lowstate->wait_for_connection();
    {
        auto busy = std::make_shared<std::atomic<bool>>(false);
        unitree::robot::ChannelSubscriber<CmdPacket> watch(command);
        watch.InitChannel([busy](const void*) { busy->store(true); });
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        if (*busy) throw std::runtime_error("Command channel already active. Refusing takeover.");
    }
    FSMState::lowcmd = std::make_unique<LowCmd_t>(command, FSMState::lowstate);
    {
        CtrlFSM fsm(param::config["FSM"]);
        fsm.start();
        while (!stopped) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    FSMState::lowstate->fault = true;
    FSMState::lowcmd->unlockAndPublish();
    FSMState::lowcmd.reset();
    FSMState::lowstate.reset();
    return 0;
} catch (const std::exception& e) {
    std::cerr << "Go2 controller stopped: " << e.what() << std::endl;
    FSMState::lowcmd.reset();
    FSMState::lowstate.reset();
    return 1;
}
