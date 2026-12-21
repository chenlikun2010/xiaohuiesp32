#pragma once

#include <cstdint>

// Serialized by AudioService::audio_queue_mutex_. A delayed MQTT publish must
// never release a newer turn's audio or let a previous encoder refill its queue.
class UplinkTurn {
public:
    uint32_t Begin() {
        state_ = State::Starting;
        return ++id_;
    }

    void Close() {
        ++id_;
        state_ = State::Closed;
    }

    bool Pending(uint32_t id) const {
        return id == id_ && state_ == State::Starting;
    }

    bool Complete(uint32_t id, bool sent) {
        if (!Pending(id)) return false;
        state_ = sent ? State::Ready : State::Closed;
        return true;
    }

    bool CanQueue() const { return state_ != State::Closed; }
    bool CanSend() const { return state_ == State::Ready; }
    uint32_t Id() const { return id_; }

private:
    enum class State { Closed, Starting, Ready };
    uint32_t id_ = 0;
    State state_ = State::Closed;
};
