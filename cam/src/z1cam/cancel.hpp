// Cooperative cancellation for long CAM runs (one run at a time per process).
#pragma once
#include <atomic>
#include <stdexcept>

namespace z1 {

struct CancelledError : std::runtime_error {
    CancelledError() : std::runtime_error("cancelled") {}
};

inline std::atomic<bool>& cancel_flag() {
    static std::atomic<bool> f{false};
    return f;
}
inline bool cancel_requested() { return cancel_flag().load(std::memory_order_relaxed); }
inline void throw_if_cancelled() {
    if (cancel_requested()) throw CancelledError();
}

}  // namespace z1
