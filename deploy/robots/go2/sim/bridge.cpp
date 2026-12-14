// Headless MuJoCo peer for the Go2 controller. Loopback only.
#include "Types.h"
#include "Loopback.h"
#include <mujoco/mujoco.h>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <algorithm>

using Clock = go2check::Clock;
using namespace std::chrono;
struct Inbox {
    std::mutex lock;
    CmdPacket cmd{};
    Clock::time_point stamp{};
    uint64_t count = 0;
    bool bad = false;
};

static std::array<float,3> plan(double t) {
    if (t < 2) return {};
    if (t < 5) return {.45f,0,0};
    if (t < 8) return {0,.25f,0};
    if (t < 11) return {0,0,.60f};
    if (t < 14) return {.40f,0,-.45f};
    if (t < 17) return {0,-.25f,0};
    if (t < 20) return {0,0,-.60f};
    if (t < 23) return {-.30f,0,0};
    return {};
}

void require(bool ok, const char* what) {
    if (!ok) throw std::runtime_error(what);
}

int main(int argc, char** argv) try {
    require(argc == 4, "expected flat.xml trace.csv nominal|faults");
    const bool faults = std::string(argv[3]) == "faults";
    require(faults || std::string(argv[3]) == "nominal", "unknown scenario");
    char error[1024]{};
    std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(mj_loadXML(argv[1],nullptr,error,sizeof error),mj_deleteModel);
    auto m = model.get();
    require(m, error);
    require(m->nu==12 && m->nq==19 && std::abs(m->opt.timestep-.002)<1e-10,"unexpected dimensions or period");
    std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(m),mj_deleteData);
    auto d = data.get();
    const int gyro=mj_name2id(m,mjOBJ_SENSOR,"imu_gyro"), quat=mj_name2id(m,mjOBJ_SENSOR,"imu_quat");
    const int base=mj_name2id(m,mjOBJ_BODY,"base_link"), floor=mj_name2id(m,mjOBJ_GEOM,"floor");
    require(gyro>=0 && quat>=0 && base>=0 && floor>=0, "missing IMU or base");
    int qi[12], vi[12];
    const char* legs[]={"FR","FL","RR","RL"};
    const char* joints[]={"hip","thigh","calf"};
    for (int i=0;i<12;++i) {
        auto name=std::string(legs[i/3])+"_"+joints[i%3];
        require(mj_name2id(m,mjOBJ_ACTUATOR,name.c_str())==i,"motor order mismatch");
        int j = m->actuator_trnid[2*i];
        require(mj_name2id(m,mjOBJ_JOINT,(name+"_joint").c_str())==j,"joint mapping mismatch");
        qi[i]=m->jnt_qposadr[j]; vi[i]=m->jnt_dofadr[j];
        d->qpos[qi[i]]=i%3==0?0:i%3==1?1.36:-2.65;
    }
    d->qpos[2]=.14;
    mj_forward(m,d);
    sandbox::init();
    auto box=std::make_shared<Inbox>();
    unitree::robot::ChannelSubscriber<CmdPacket> rx(sandbox::command);
    rx.InitChannel([box](const void* p){
        const auto& a=*static_cast<const CmdPacket*>(p);
        std::lock_guard<std::mutex> lock(box->lock);
        box->bad |= a.crc()!=packet_crc(a);
        for(int i=0;i<12;++i) {
            const auto& v=a.motor_cmd()[i];
            box->bad |= !std::isfinite(v.kp()+v.kd()+v.dq()+v.q()+v.tau()) ||
                (v.kp()>0 && !go2check::in_range(i,v.q()));
        }
        box->stamp=Clock::now(); box->cmd=a; ++box->count;
    });
    unitree::robot::ChannelPublisher<StatePacket> tx(sandbox::state);
    tx.InitChannel();
    std::ofstream out(argv[2]);
    require(out.good(),"cannot open trace");
    out<<"s,wall,tick,cmd_count,kp,age_ms,vx_ref,vy_ref,wz_ref,vx,vy,wz,height,tilt";
    for(int i=0;i<19;i++)out<<",qpos"<<i;
    for(int i=0;i<12;i++)out<<",target"<<i;
    out<<"\n"<<std::setprecision(9);
    StatePacket s{};
    auto begin=Clock::now(), deadline=begin;
    int connected=-1, stand=-1, active=-1, frozen=-1, release=-1, second=-1;
    uint64_t received=0;
    double peak=0, worst_age=0;
    for(int k=0;k<26000;++k) {
        auto now=Clock::now();
        CmdPacket cmd{};
        double age=0;
        {
            std::lock_guard<std::mutex> lock(box->lock);
            require(!box->bad,"corrupt or invalid command");
            cmd=box->cmd;
            received=box->count;
            if(received) age=duration<double,std::milli>(Clock::now()-box->stamp).count();
        }
        if(received && connected<0) connected=k;
        require(connected>=0 || k<6500,"no controller command within 13 s");
        require(age<100,"command timeout");
        if (connected>=0 && stand<0 && cmd.motor_cmd()[0].kp()>40) stand=k;
        if (stand>=0 && active<0 && cmd.motor_cmd()[0].kp()==25) active=k;
        if (connected>=0) require(stand>=0 || k-connected<700,"FixStand not entered");
        if (stand>=0) require(active>=0 || k-stand<1800,"Velocity not entered");
        const int frame=active<0?-1:k-active;
        const auto ref=plan(frame*.002);
        unitree::common::REMOTE_DATA_RX remote{};
        remote.RF_RX.head[0]=0xfe;
        remote.RF_RX.ly=ref[0]; remote.RF_RX.lx=-ref[1]; remote.RF_RX.rx=-ref[2];
        auto& btn=remote.RF_RX.btn.components;
        if(connected>=0 && k-connected>=60 && k-connected<220) btn.L2=1;
        if(connected>=0 && k-connected>=135 && k-connected<210) btn.A=1;
        if(stand>=0 && k-stand>=1200 && k-stand<1250) btn.Start=1;
        if(faults && frame>=250) {
            if (frozen<0) frozen=k;
            const int t=k-frozen;
            if(t<90 && cmd.motor_cmd()[0].kp()==0 && release<0) {
                release=k;
                std::cout<<"frozen_to_passive_ms="<<2*t<<std::endl;
            }
            if(t==90) require(release>=0,"frozen tick did not force Passive");
            if(t>145 && t<315) btn.L2=1;
            if(t>220 && t<300) btn.A=1;
            if(t>=1430 && t<1480) btn.Start=1;
            if(t>=1430 && second<0 && cmd.motor_cmd()[0].kp()==25) {
                second=k;
                std::cout<<"valid_reentry=1"<<std::endl;
            }
            require(second>=0 || t<1610,"failed to re-enter Velocity");
            if(second>=0 && k-second>=120 && cmd.motor_cmd()[0].kp()==0) {
                std::cout<<"invalid_imu_to_passive_ms="<<2*(k-second-120)<<std::endl;
                require(k-second>120 && k-second<160,"unexpected IMU response");
                return 0;
            }
            if(second>=0) require(k-second<165,"invalid IMU still active");
        } else if(active>=0) {
            require(cmd.motor_cmd()[0].kp()==25, "unexpected exit from Velocity");
        }
        if(frozen<0 || k-frozen>=90) s.tick()=2*k+1;
        std::memcpy(s.wireless_remote().data(),&remote,sizeof(remote));
        for(int i=0;i<12;++i) {
            auto& v=s.motor_state()[i];
            v.q()=d->qpos[qi[i]]; v.dq()=d->qvel[vi[i]];
        }
        mj_forward(m,d);
        for(int i=0;i<4;++i) s.imu_state().quaternion()[i]=d->sensordata[m->sensor_adr[quat]+i];
        for(int i=0;i<3;++i) s.imu_state().gyroscope()[i]=d->sensordata[m->sensor_adr[gyro]+i];
        if(second>=0 && k-second>=120) s.imu_state().quaternion()={0,0,0,0};
        s.crc()=packet_crc(s);
        require(tx.Write(s),"could not publish state");
        if(stand>=0 && frozen<0) {
            for(int i=0;i<12;++i) {
                const auto& a=cmd.motor_cmd()[i];
                d->ctrl[i]=a.kp()*(a.q()-d->qpos[qi[i]])+a.kd()*(a.dq()-d->qvel[vi[i]])+a.tau();
            }
            mj_step(m,d);
            mj_forward(m,d);
        }
        if(active>=0) {
            const auto R=d->xmat+9*base;
            double vel[3]; mju_mulMatTVec3(vel,R,d->qvel);
            const auto tilt=std::acos(std::clamp(R[8],-1.,1.))*180/3.141592653589793;
            peak=std::max(peak,tilt); worst_age=std::max(worst_age,age);
            out<<frame*.002<<','<<duration<double>(now-begin).count()<<','<<s.tick()<<','<<received
               <<','<<cmd.motor_cmd()[0].kp()<<','<<age;
            for(auto x:ref)out<<','<<x;
            out<<','<<vel[0]<<','<<vel[1]<<','<<d->qvel[5]<<','<<d->qpos[2]<<','<<tilt;
            for(int i=0;i<19;++i)out<<','<<d->qpos[i];
            for(int i=0;i<12;++i)out<<','<<cmd.motor_cmd()[i].q();
            out<<'\n';
            require(tilt<57.3 && d->qpos[2]>.14,"unstable posture");
            for(int i=0;i<d->ncon;i++) {
                const int* pair=d->contact[i].geom;
                require(!((pair[0]==floor && m->geom_bodyid[pair[1]]==base) ||
                          (pair[1]==floor && m->geom_bodyid[pair[0]]==base)), "base touched floor");
            }
            if(!faults && frame==12999) {
                std::cout<<"completed=26s peak_deg="<<peak<<" worst_age_ms="<<worst_age
                         <<" commands_received="<<received<<std::endl;
                return 0;
            }
        }
        deadline+=milliseconds(2);
        std::this_thread::sleep_until(deadline);
    }
    throw std::runtime_error("scenario timeout");
} catch(const std::exception& e) {
    std::cerr<<"Bridge stopped: "<<e.what()<<std::endl;
    return 1;
}
