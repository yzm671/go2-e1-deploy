// Modified for the Go2 E1 deployment experiment. See NOTICE.md.
#pragma once

#include "Go2Checks.h"
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <unitree/dds_wrapper/common/crc.h>
#include <unitree/dds_wrapper/common/unitree_joystick.hpp>
#include <unitree/common/time/time_tool.hpp>
#include <cstring>
#include <mutex>
#include <thread>
#include <stdexcept>

using StatePacket = unitree_go::msg::dds_::LowState_;
using CmdPacket = unitree_go::msg::dds_::LowCmd_;

template<class T> uint32_t packet_crc(const T& packet) {
    static_assert(sizeof(T) % 4 == 0);
    std::array<uint32_t, sizeof(T) / 4> words{};
    std::memcpy(words.data(), &packet, sizeof(T));
    return crc32_core(words.data(), words.size() - 1);
}

// The DDS callback writes only the inbox. The FSM owns msg_ and joystick
// for the entire cycle, including observation construction and inference.
class LowState_t {
    struct Inbox {
        std::mutex mutex;
        StatePacket packet{};
        go2check::Progress progress;
        bool invalid = false;
    };
    std::shared_ptr<Inbox> inbox_ = std::make_shared<Inbox>();
    unitree::robot::ChannelSubscriber<StatePacket> sub_;
    go2check::Clock::time_point stamp_{};
    go2check::Clock::time_point last_remote_ = go2check::Clock::now();
    bool invalid_ = true;
public:
    using SharedPtr = std::shared_ptr<LowState_t>;
    StatePacket msg_{};
    std::mutex mutex_; // BaseArticulation takes this while copying the snapshot.
    unitree::common::UnitreeJoystick joystick;
    bool fault = false;
    explicit LowState_t(const std::string& topic) : sub_(topic) {
        sub_.InitChannel([box=inbox_](const void* data) {
            const auto& s = *static_cast<const StatePacket*>(data);
            std::lock_guard<std::mutex> lock(box->mutex);
            if (s.crc() != packet_crc(s) || !go2check::finite_state(s)) {
                box->invalid = true;
                return;
            }
            auto prev = box->progress;
            if (!box->progress.advance(s.tick(), go2check::Clock::now())) box->invalid = true;
            if (!prev.seen || prev.last != box->progress.last) box->packet = s;
        });
    }
    void update() {
        unitree::common::REMOTE_DATA_RX remote{};
        {
            std::lock_guard<std::mutex> lock(inbox_->mutex);
            invalid_ = inbox_->invalid || inbox_->progress.expired(go2check::Clock::now());
            inbox_->invalid = false;
            stamp_ = inbox_->progress.stamp;
            if (!invalid_) msg_ = inbox_->packet;
        }
        if (!invalid_) {
            std::memcpy(&remote, msg_.wireless_remote().data(), sizeof(remote));
            bool present = false;
            for (auto b : msg_.wireless_remote()) present |= b != 0;
            if (present) last_remote_ = stamp_;
            // Same absent-remote convention and timeout as the SDK LowState.
            if (stamp_ - last_remote_ > std::chrono::seconds(3)) invalid_ = true;
            const auto& r = remote.RF_RX;
            for (float x : {r.lx, r.ly, r.rx, r.ry})
                if (!std::isfinite(x) || std::abs(x) > 1.001f) invalid_ = true;
        }
        if (invalid_) remote = {};
        joystick.extract(remote);
        fault = false;
    }
    bool isTimeout() const {
        return invalid_ || fault || go2check::Clock::now() - stamp_ > go2check::timeout;
    }
    void wait_for_connection() {
        auto limit = go2check::Clock::now() + std::chrono::seconds(15);
        do {
            update();
            if (!isTimeout()) return;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        } while (go2check::Clock::now() < limit);
        throw std::runtime_error("No fresh, valid Go2 state received");
    }
};

// Use the SDK's synchronous writer. Never unlock a RealTimePublisher
// mutex that the caller did not acquire. Check the entire frame before Write.
class LowCmd_t {
    LowState_t::SharedPtr state_;
    unitree::robot::ChannelPublisher<CmdPacket> pub_;
public:
    static bool valid(const CmdPacket& packet) {
        for (int i = 0; i < 12; ++i) {
            const auto& m = packet.motor_cmd()[i];
            if (!std::isfinite(m.q()) || !std::isfinite(m.dq()) ||
                !std::isfinite(m.kp()) || !std::isfinite(m.kd()) ||
                !std::isfinite(m.tau()) || m.kp() < 0 || m.kd() < 0 ||
                (m.kp() > 0 && !go2check::in_range(i, m.q()))) return false;
        }
        return true;
    }
    CmdPacket msg_{};
    explicit LowCmd_t(const std::string& topic, LowState_t::SharedPtr state)
        : state_(std::move(state)), pub_(topic) {
        msg_.head() = {0xfe, 0xef};
        msg_.level_flag() = 0xff;
        for (auto& m : msg_.motor_cmd()) m.mode(1);
        pub_.InitChannel();
    }
    void unlockAndPublish() {
        if (!valid(msg_)) state_->fault = true;
        if (state_->isTimeout()) {
            for (int i = 0; i < 12; ++i) {
                auto& m = msg_.motor_cmd()[i];
                m.kp() = m.dq() = m.tau() = 0;
                m.kd() = 3;
                m.q() = state_->msg_.motor_state()[i].q();
            }
        }
        msg_.crc() = packet_crc(msg_);
        if (!pub_.Write(msg_)) state_->fault = true;
    }
};
