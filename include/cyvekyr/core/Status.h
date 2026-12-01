#pragma once

#include "cyvekyr/core/Types.h"

#include <optional>
#include <utility>

namespace cyvekyr {

enum class StatusCode : cysokl::u8 {
    Ok = 0,
    InvalidArgument,
    NotFound,
    OutOfRange,
    OutOfMemory,
    Unsupported,
    NotReady,
    Timeout,
    Blocked,
    InternalError,
};

[[nodiscard]] constexpr const char* toString(StatusCode c) {
    switch (c) {
    case StatusCode::Ok: return "Ok";
    case StatusCode::InvalidArgument: return "InvalidArgument";
    case StatusCode::NotFound: return "NotFound";
    case StatusCode::OutOfRange: return "OutOfRange";
    case StatusCode::OutOfMemory: return "OutOfMemory";
    case StatusCode::Unsupported: return "Unsupported";
    case StatusCode::NotReady: return "NotReady";
    case StatusCode::Timeout: return "Timeout";
    case StatusCode::Blocked: return "Blocked";
    case StatusCode::InternalError: return "InternalError";
    }
    return "Unknown";
}

/// Lightweight status (message must point to static storage).
struct Status {
    StatusCode code = StatusCode::Ok;
    const char* message = "";

    [[nodiscard]] constexpr bool ok() const { return code == StatusCode::Ok; }
    [[nodiscard]] static constexpr Status Ok() { return {}; }
    [[nodiscard]] static constexpr Status Error(StatusCode c, const char* msg) { return {c, msg}; }
};

template <typename T>
class Result {
public:
    Result(T value) : value_(std::move(value)) {}
    Result(Status status) : status_(status) {}

    [[nodiscard]] bool ok() const { return status_.ok() && value_.has_value(); }
    [[nodiscard]] const Status& status() const { return status_; }
    [[nodiscard]] T& value() { return *value_; }
    [[nodiscard]] const T& value() const { return *value_; }

private:
    Status status_{};
    std::optional<T> value_{};
};

} // namespace cyvekyr
