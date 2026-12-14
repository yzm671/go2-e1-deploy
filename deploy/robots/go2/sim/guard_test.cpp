#include "Types.h"
#include <limits>
#include <iostream>

static void check(bool ok, const char* msg) {
    if (!ok) throw std::runtime_error(msg);
}

int main() {
    using namespace std::chrono;
    using namespace go2check;
    Progress p;
    const auto t = Clock::now();
    check(p.expired(t), "startup before first packet");
    check(p.advance(0xfffffffeu, t) && p.advance(1, t+milliseconds(2)), "tick wrap");
    check(!p.advance(0, t+milliseconds(4)), "backwards tick");
    check(p.advance(1,t+milliseconds(90)), "short duplicate");
    check(!p.advance(1,t+milliseconds(103)), "frozen counter");
    check(!p.advance(2,t+milliseconds(104)), "late resumption");
    check(p.advance(3,t+milliseconds(106)), "fresh stream");
    StatePacket state{};
    check(!finite_state(state), "zero IMU");
    state.imu_state().quaternion()[0]=1;
    check(finite_state(state), "identity IMU");
    const float nan = std::numeric_limits<float>::quiet_NaN();
    state.motor_state()[11].dq()=nan;
    check(!finite_state(state), "NaN joint velocity");
    state.motor_state()[11].dq()=0;
    state.imu_state().gyroscope()[1]=nan;
    check(!finite_state(state), "NaN gyro");
    CmdPacket cmd{};
    for (int i=0;i<12;++i) {
        auto& m=cmd.motor_cmd()[i];
        m.kp()=25;
        m.q()=i%3==0?0:i%3==1?.8f:-1.5f;
        check(in_range(i,m.q()), "valid stance");
        check(!in_range(i,nan) && !in_range(i,5.f), "invalid target");
        if(i%3==2) check(!in_range(i,0), "zero startup target");
    }
    check(LowCmd_t::valid(cmd),"valid frame");
    cmd.motor_cmd()[11].q()=0;
    check(!LowCmd_t::valid(cmd),"one out-of-bounds joint rejects entire frame");
    cmd.motor_cmd()[11].q()=-1.5f;
    cmd.motor_cmd()[0].kd()=nan;
    check(!LowCmd_t::valid(cmd),"invalid gain");
    std::cout << "PASS: timestamps, IMU, joints, gains and whole-frame rejection\n";
}
