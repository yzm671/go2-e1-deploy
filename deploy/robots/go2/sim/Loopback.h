#pragma once
// These are private topics. Simulation never uses the hardware domain,
// the hardware topics or a configurable network interface.
namespace sandbox {
inline constexpr int domain = 71;
inline constexpr char state[] = "rt/go2_e1_sandbox/state";
inline constexpr char command[] = "rt/go2_e1_sandbox/command";
inline void init() {
    unitree::robot::ChannelFactory::Instance()->Init(domain, "lo");
}
}
