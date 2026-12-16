//! Emits C++20 header-only RAII bindings with chainable per-signal `.Refresh()`,
//! rich freshness/age/changed/fail-loud semantics, pure WPILib value-type geometry
//! conversions, and `CMakeLists.txt`.

use crate::spec::{GENERATED_BANNER, GeneratedFile, PACKAGE_VERSION};

pub fn generate() -> Vec<GeneratedFile> {
    vec![
        GeneratedFile {
            rel_path: "bindings/cpp/include/pdlib/pdlib.hpp".to_owned(),
            content: emit_hpp(),
        },
        GeneratedFile {
            rel_path: "bindings/cpp/include/pdlib/wpilib_geom.hpp".to_owned(),
            content: emit_wpilib_geom_hpp(),
        },
        GeneratedFile {
            rel_path: "bindings/cpp/CMakeLists.txt".to_owned(),
            content: emit_cmake(),
        },
        GeneratedFile {
            rel_path: "bindings/cpp/cmake/PDLibConfig.cmake.in".to_owned(),
            content: emit_cmake_config_in(),
        },
    ]
}

fn emit_hpp() -> String {
    format!(
        r#"// {GENERATED_BANNER}
#pragma once

#include <pdlib.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace pdlib {{

enum class SignalStatus : int32_t {{
    Ok = PDLIB_SIGNAL_OK,
    Stale = PDLIB_SIGNAL_STALE,
    Disconnected = PDLIB_SIGNAL_DISCONNECTED,
    NotAvailable = PDLIB_SIGNAL_NOT_AVAILABLE,
}};

enum class ValueType : int32_t {{
    Null = PDLIB_VAL_NULL,
    Bool = PDLIB_VAL_BOOL,
    Int = PDLIB_VAL_INT,
    Float = PDLIB_VAL_FLOAT,
    String = PDLIB_VAL_STRING,
    FloatArray = PDLIB_VAL_FLOAT_ARRAY,
    Bytes = PDLIB_VAL_BYTES,
    Json = PDLIB_VAL_JSON,
}};

class SignalException : public std::runtime_error {{
public:
    SignalException(SignalStatus status, std::string msg)
        : std::runtime_error(std::move(msg)), status_(status) {{}}
    [[nodiscard]] SignalStatus Status() const noexcept {{ return status_; }}

private:
    SignalStatus status_;
}};

struct Vec3 {{
    double x{{0.0}};
    double y{{0.0}};
    double z{{0.0}};
}};

struct Quaternion {{
    double w{{1.0}};
    double x{{0.0}};
    double y{{0.0}};
    double z{{0.0}};

    [[nodiscard]] double yaw_rad() const noexcept {{
        double siny = 2.0 * (w * z + x * y);
        double cosy = 1.0 - 2.0 * (y * y + z * z);
        return std::atan2(siny, cosy);
    }}
}};

struct Pose2d {{
    double x{{0.0}};
    double y{{0.0}};
    double yaw_rad{{0.0}};
}};

struct Pose3d {{
    Vec3 translation{{}};
    Quaternion rotation{{}};

    [[nodiscard]] double x() const noexcept {{ return translation.x; }}
    [[nodiscard]] double y() const noexcept {{ return translation.y; }}
    [[nodiscard]] double z() const noexcept {{ return translation.z; }}
    [[nodiscard]] double yaw_rad() const noexcept {{ return rotation.yaw_rad(); }}
    [[nodiscard]] Pose2d to_pose2d() const noexcept {{ return {{x(), y(), yaw_rad()}}; }}
}};

struct Transform3d {{
    Vec3 translation{{}};
    Quaternion rotation{{}};
}};

struct PoseEstimate {{
    Pose3d pose{{}};
    uint64_t timestamp_ns{{0}};
    double age_s{{std::numeric_limits<double>::infinity()}};
    uint64_t sequence{{0}};
    double latency_s{{0.0}};
    double avg_tag_dist_m{{0.0}};
    double avg_tag_area{{0.0}};
    double ambiguity{{0.0}};
    uint32_t tag_count{{0}};
    SignalStatus status{{SignalStatus::NotAvailable}};
    std::array<double, 6> std_devs{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

    [[nodiscard]] double timestamp_s() const noexcept {{
        return static_cast<double>(timestamp_ns) * 1e-9;
    }}
    [[nodiscard]] bool is_fresh() const noexcept {{ return status == SignalStatus::Ok; }}
    [[nodiscard]] bool has_std_devs() const noexcept {{
        for (double v : std_devs) {{
            if (v > 0.0 && std::isfinite(v)) return true;
        }}
        return false;
    }}
}};

struct ImuSample {{
    Quaternion orientation{{}};
    Vec3 accel{{}};
    Vec3 gyro{{}};
    Vec3 mag{{}};
    double roll_rad{{0.0}};
    double pitch_rad{{0.0}};
    double yaw_rad{{0.0}};
    double temperature_c{{0.0}};
    double rate_hz{{0.0}};
    uint64_t timestamp_ns{{0}};
    double age_s{{std::numeric_limits<double>::infinity()}};
    uint64_t sequence{{0}};
    SignalStatus status{{SignalStatus::NotAvailable}};

    [[nodiscard]] bool is_fresh() const noexcept {{ return status == SignalStatus::Ok; }}
}};

struct PortValue {{
    ValueType type{{ValueType::Null}};
    SignalStatus status{{SignalStatus::NotAvailable}};
    uint64_t timestamp_ns{{0}};
    double age_s{{std::numeric_limits<double>::infinity()}};
    uint64_t sequence{{0}};
    bool bool_val{{false}};
    int64_t int_val{{0}};
    double float_val{{0.0}};
    std::string json{{}};

    [[nodiscard]] bool is_fresh() const noexcept {{ return status == SignalStatus::Ok; }}
    [[nodiscard]] std::optional<double> as_f64() const noexcept {{
        if (type == ValueType::Float || type == ValueType::Int || type == ValueType::Bool) {{
            return float_val;
        }}
        return std::nullopt;
    }}
    [[nodiscard]] std::optional<int64_t> as_i64() const noexcept {{
        if (type == ValueType::Int || type == ValueType::Float || type == ValueType::Bool) {{
            return int_val;
        }}
        return std::nullopt;
    }}
    [[nodiscard]] std::optional<bool> as_bool() const noexcept {{
        if (type == ValueType::Bool || type == ValueType::Int) {{
            return bool_val;
        }}
        return std::nullopt;
    }}
}};

namespace detail {{

inline void check_rc(int32_t rc) {{
    if (rc < 0) {{
        const char *msg = pdlib_last_error();
        throw std::runtime_error(msg && msg[0] ? msg : "pdlib call failed");
    }}
}}

inline void require_fresh(SignalStatus st, double age_s, double max_age_s, std::string_view label) {{
    if (st == SignalStatus::Disconnected) {{
        throw SignalException(st, std::string(label) + ": disconnected");
    }}
    if (st == SignalStatus::NotAvailable || !std::isfinite(age_s)) {{
        throw SignalException(SignalStatus::NotAvailable, std::string(label) + ": missing sample");
    }}
    if (st == SignalStatus::Stale || (max_age_s >= 0.0 && age_s > max_age_s)) {{
        throw SignalException(SignalStatus::Stale, std::string(label) + ": stale sample");
    }}
}}

inline PoseEstimate from_c(const PdPoseEstimate &c) noexcept {{
    return PoseEstimate{{
        Pose3d{{
            Vec3{{c.pose.translation.x, c.pose.translation.y, c.pose.translation.z}},
            Quaternion{{c.pose.rotation.w, c.pose.rotation.x, c.pose.rotation.y, c.pose.rotation.z}},
        }},
        c.timestamp_ns,
        c.age_s,
        c.sequence,
        c.latency_s,
        c.avg_tag_dist_m,
        c.avg_tag_area,
        c.ambiguity,
        c.tag_count,
        static_cast<SignalStatus>(c.status),
        std::array<double, 6>{{
            c.std_devs[0], c.std_devs[1], c.std_devs[2],
            c.std_devs[3], c.std_devs[4], c.std_devs[5],
        }},
    }};
}}

inline ImuSample from_c(const PdImuSample &c) noexcept {{
    return ImuSample{{
        Quaternion{{c.orientation.w, c.orientation.x, c.orientation.y, c.orientation.z}},
        Vec3{{c.accel.x, c.accel.y, c.accel.z}},
        Vec3{{c.gyro.x, c.gyro.y, c.gyro.z}},
        Vec3{{c.mag.x, c.mag.y, c.mag.z}},
        c.roll_rad,
        c.pitch_rad,
        c.yaw_rad,
        c.temperature_c,
        c.rate_hz,
        c.timestamp_ns,
        c.age_s,
        c.sequence,
        static_cast<SignalStatus>(c.status),
    }};
}}

}} // namespace detail

/// Optional configuration (never required in normal user code).
inline void configure(
    std::optional<std::string_view> default_address = std::nullopt,
    std::optional<std::string_view> key_path = std::nullopt,
    uint32_t stale_timeout_ms = 0
) {{
    std::string a = default_address ? std::string(*default_address) : std::string();
    std::string k = key_path ? std::string(*key_path) : std::string();
    detail::check_rc(pdlib_configure(
        default_address ? a.c_str() : nullptr,
        key_path ? k.c_str() : nullptr,
        stale_timeout_ms
    ));
}}

/// Type-erased refreshable handle for optional batched `refresh_all`.
class SignalHandle {{
public:
    explicit SignalHandle(PdSignal *raw) : handle_(raw, &pdlib_signal_free) {{}}
    SignalHandle &Refresh() {{
        detail::check_rc(pdlib_signal_refresh(handle_.get()));
        return *this;
    }}
    [[nodiscard]] bool HasUpdated() const {{ return pdlib_signal_has_updated(handle_.get()) == 1; }}
    [[nodiscard]] uint64_t Sequence() const {{ return pdlib_signal_sequence(handle_.get()); }}
    [[nodiscard]] double AgeSeconds() const {{ return pdlib_signal_age_s(handle_.get()); }}
    [[nodiscard]] PdSignal *raw() const noexcept {{ return handle_.get(); }}

private:
    std::unique_ptr<PdSignal, decltype(&pdlib_signal_free)> handle_{{nullptr, &pdlib_signal_free}};
}};

inline std::vector<SignalStatus> refresh_all(std::span<const SignalHandle *const> signals) {{
    const size_t count = signals.size();
    std::vector<SignalStatus> out;
    out.reserve(count);
    if (count == 0) {{
        return out;
    }}
    if (count <= 16) {{
        PdSignal *ptrs[16];
        int32_t raw_status[16];
        for (size_t i = 0; i < count; ++i) {{
            ptrs[i] = signals[i] ? signals[i]->raw() : nullptr;
            raw_status[i] = PDLIB_SIGNAL_NOT_AVAILABLE;
        }}
        detail::check_rc(pdlib_refresh_all(ptrs, count, raw_status));
        for (size_t i = 0; i < count; ++i) {{
            out.push_back(static_cast<SignalStatus>(raw_status[i]));
        }}
        return out;
    }}
    std::vector<PdSignal *> ptrs;
    ptrs.reserve(count);
    for (const SignalHandle *s : signals) {{
        ptrs.push_back(s ? s->raw() : nullptr);
    }}
    std::vector<int32_t> raw_status(count, PDLIB_SIGNAL_NOT_AVAILABLE);
    detail::check_rc(pdlib_refresh_all(ptrs.data(), count, raw_status.data()));
    for (int32_t st : raw_status) {{
        out.push_back(static_cast<SignalStatus>(st));
    }}
    return out;
}}

/// Chainable per-signal handle for a pipeline's PoseEstimate.
class PoseSignal {{
public:
    PoseSignal(std::shared_ptr<PdPipeline> pipe, std::string port = {{}})
        : pipe_(std::move(pipe)), port_(std::move(port)) {{}}

    PoseSignal &Refresh() {{
        PdPoseEstimate c{{}};
        if (port_.empty()) {{
            detail::check_rc(pdlib_pipeline_pose(pipe_.get(), &c));
        }} else {{
            detail::check_rc(pdlib_pipeline_pose_on(pipe_.get(), port_.c_str(), &c));
        }}
        latest_ = detail::from_c(c);
        updated_ = latest_.sequence > last_seq_;
        last_seq_ = latest_.sequence;
        refreshed_ = true;
        return *this;
    }}
    PoseSignal &refresh() {{ return Refresh(); }}

    [[nodiscard]] PoseEstimate Get() const {{ return refreshed_ ? latest_ : peek(); }}
    [[nodiscard]] PoseEstimate GetOrThrow(double max_age_s = -1.0) const {{
        PoseEstimate cur = Get();
        detail::require_fresh(cur.status, cur.age_s, max_age_s, "pose");
        return cur;
    }}
    [[nodiscard]] double AgeSeconds() const noexcept {{ return Get().age_s; }}
    [[nodiscard]] double AgeMs() const noexcept {{ double s = AgeSeconds(); return std::isfinite(s) ? s * 1e3 : s; }}
    [[nodiscard]] bool IsPresent() const noexcept {{ return Get().sequence > 0; }}
    [[nodiscard]] bool IsFresh(double max_age_s = 0.25) const noexcept {{
        auto cur = Get();
        return cur.status == SignalStatus::Ok && cur.age_s <= max_age_s;
    }}
    [[nodiscard]] bool IsStale(double max_age_s = 0.25) const noexcept {{ return !IsFresh(max_age_s); }}
    [[nodiscard]] bool HasUpdated() const noexcept {{ return refreshed_ ? updated_ : (peek().sequence > last_seq_); }}
    [[nodiscard]] uint64_t Sequence() const noexcept {{ return Get().sequence; }}
    [[nodiscard]] uint64_t TimestampNs() const noexcept {{ return Get().timestamp_ns; }}
    [[nodiscard]] double TimestampSeconds() const noexcept {{ return Get().timestamp_s(); }}
    [[nodiscard]] SignalStatus Status() const noexcept {{ return Get().status; }}

private:
    [[nodiscard]] PoseEstimate peek() const {{
        PdPoseEstimate c{{}};
        if (port_.empty()) {{
            detail::check_rc(pdlib_pipeline_pose(pipe_.get(), &c));
        }} else {{
            detail::check_rc(pdlib_pipeline_pose_on(pipe_.get(), port_.c_str(), &c));
        }}
        return detail::from_c(c);
    }}

    std::shared_ptr<PdPipeline> pipe_;
    std::string port_;
    PoseEstimate latest_{{}};
    uint64_t last_seq_{{0}};
    bool updated_{{false}};
    bool refreshed_{{false}};
}};

/// Chainable per-signal handle for any custom Daedalus output port.
class PortSignal {{
public:
    PortSignal(std::shared_ptr<PdPipeline> pipe, std::string port)
        : pipe_(std::move(pipe)), port_(std::move(port)) {{}}

    PortSignal &Refresh() {{
        read_into(latest_);
        updated_ = latest_.sequence > last_seq_;
        last_seq_ = latest_.sequence;
        refreshed_ = true;
        return *this;
    }}
    PortSignal &refresh() {{ return Refresh(); }}

    [[nodiscard]] PortValue Get() const {{ return refreshed_ ? latest_ : peek(); }}
    [[nodiscard]] std::optional<double> AsDouble() const {{ return refreshed_ ? latest_.as_f64() : peek().as_f64(); }}
    [[nodiscard]] double AsDouble(double fallback) const {{
        return (refreshed_ ? latest_.as_f64() : peek().as_f64()).value_or(fallback);
    }}
    [[nodiscard]] double AsDoubleOrThrow(double max_age_s = -1.0) const {{
        if (refreshed_) {{
            detail::require_fresh(latest_.status, latest_.age_s, max_age_s, port_);
            auto v = latest_.as_f64();
            if (!v) throw SignalException(latest_.status, port_ + ": type mismatch (expected double)");
            return *v;
        }}
        auto cur = peek();
        detail::require_fresh(cur.status, cur.age_s, max_age_s, port_);
        auto v = cur.as_f64();
        if (!v) throw SignalException(cur.status, port_ + ": type mismatch (expected double)");
        return *v;
    }}
    [[nodiscard]] int64_t AsIntOrThrow(double max_age_s = -1.0) const {{
        if (refreshed_) {{
            detail::require_fresh(latest_.status, latest_.age_s, max_age_s, port_);
            auto v = latest_.as_i64();
            if (!v) throw SignalException(latest_.status, port_ + ": type mismatch (expected int64)");
            return *v;
        }}
        auto cur = peek();
        detail::require_fresh(cur.status, cur.age_s, max_age_s, port_);
        auto v = cur.as_i64();
        if (!v) throw SignalException(cur.status, port_ + ": type mismatch (expected int64)");
        return *v;
    }}
    [[nodiscard]] bool AsBoolOrThrow(double max_age_s = -1.0) const {{
        if (refreshed_) {{
            detail::require_fresh(latest_.status, latest_.age_s, max_age_s, port_);
            auto v = latest_.as_bool();
            if (!v) throw SignalException(latest_.status, port_ + ": type mismatch (expected bool)");
            return *v;
        }}
        auto cur = peek();
        detail::require_fresh(cur.status, cur.age_s, max_age_s, port_);
        auto v = cur.as_bool();
        if (!v) throw SignalException(cur.status, port_ + ": type mismatch (expected bool)");
        return *v;
    }}
    [[nodiscard]] double AgeSeconds() const noexcept {{ return refreshed_ ? latest_.age_s : peek().age_s; }}
    [[nodiscard]] double AgeMs() const noexcept {{ double s = AgeSeconds(); return std::isfinite(s) ? s * 1e3 : s; }}
    [[nodiscard]] bool IsPresent() const noexcept {{ return (refreshed_ ? latest_.sequence : peek().sequence) > 0; }}
    [[nodiscard]] bool IsFresh(double max_age_s = 0.25) const noexcept {{
        if (refreshed_) {{
            return latest_.status == SignalStatus::Ok && latest_.age_s <= max_age_s;
        }}
        auto cur = peek();
        return cur.status == SignalStatus::Ok && cur.age_s <= max_age_s;
    }}
    [[nodiscard]] bool IsStale(double max_age_s = 0.25) const noexcept {{ return !IsFresh(max_age_s); }}
    [[nodiscard]] bool HasUpdated() const noexcept {{ return refreshed_ ? updated_ : (peek().sequence > last_seq_); }}
    [[nodiscard]] uint64_t Sequence() const noexcept {{ return refreshed_ ? latest_.sequence : peek().sequence; }}
    [[nodiscard]] uint64_t TimestampNs() const noexcept {{ return refreshed_ ? latest_.timestamp_ns : peek().timestamp_ns; }}
    [[nodiscard]] double TimestampSeconds() const noexcept {{ return static_cast<double>(TimestampNs()) * 1e-9; }}
    [[nodiscard]] SignalStatus Status() const noexcept {{ return refreshed_ ? latest_.status : peek().status; }}

private:
    void read_into(PortValue &dst) const {{
        PdPortMeta meta{{}};
        char stack_buf[256];
        size_t len = 0;
        int32_t rc = pdlib_pipeline_output(
            pipe_.get(), port_.c_str(), &meta, stack_buf, sizeof(stack_buf), &len
        );
        if (rc == PDLIB_OK) {{
            dst.json.assign(stack_buf, len);
        }} else if (rc == PDLIB_E_BUFFER) {{
            dst.json.resize(len + 1);
            detail::check_rc(pdlib_pipeline_output(
                pipe_.get(), port_.c_str(), &meta, dst.json.data(), dst.json.size(), &len
            ));
            dst.json.resize(len);
        }} else {{
            detail::check_rc(rc);
        }}
        dst.type = static_cast<ValueType>(meta.value_type);
        dst.status = static_cast<SignalStatus>(meta.status);
        dst.timestamp_ns = meta.timestamp_ns;
        dst.age_s = meta.age_s;
        dst.sequence = meta.sequence;
        dst.bool_val = meta.bool_val != 0;
        dst.int_val = meta.int_val;
        dst.float_val = meta.float_val;
    }}

    [[nodiscard]] PortValue peek() const {{
        PortValue out{{}};
        read_into(out);
        return out;
    }}

    std::shared_ptr<PdPipeline> pipe_;
    std::string port_;
    PortValue latest_{{}};
    uint64_t last_seq_{{0}};
    bool updated_{{false}};
    bool refreshed_{{false}};
}};

/// First-class handle to a specific named Daedalus pipeline on any target board.
class Pipeline {{
public:
    Pipeline(std::string_view target, std::string_view name)
        : handle_(pdlib_pipeline_new(std::string(target).c_str(), std::string(name).c_str()), &pdlib_pipeline_free) {{
        if (!handle_) {{
            throw std::runtime_error(pdlib_last_error());
        }}
    }}

    explicit Pipeline(PdPipeline *raw) : handle_(raw, &pdlib_pipeline_free) {{
        if (!handle_) {{
            throw std::runtime_error(pdlib_last_error());
        }}
    }}

    [[nodiscard]] PoseSignal Pose() const {{ return PoseSignal(handle_); }}
    [[nodiscard]] PoseSignal PoseOn(std::string_view port) const {{ return PoseSignal(handle_, std::string(port)); }}
    [[nodiscard]] PortSignal Output(std::string_view port) const {{ return PortSignal(handle_, std::string(port)); }}

    // Lowercase aliases for STL-style C++ callers
    [[nodiscard]] PoseSignal pose() const {{ return Pose(); }}
    [[nodiscard]] PoseSignal pose_on(std::string_view port) const {{ return PoseOn(port); }}
    [[nodiscard]] PortSignal output(std::string_view port) const {{ return Output(port); }}

    [[nodiscard]] std::vector<PdTagDetection> april_tags() const {{
        PdTagDetection stack[16];
        size_t n = 0;
        detail::check_rc(pdlib_pipeline_tags(handle_.get(), stack, 16, &n, nullptr, nullptr));
        if (n <= 16) {{
            return std::vector<PdTagDetection>(stack, stack + n);
        }}
        std::vector<PdTagDetection> out(n);
        detail::check_rc(pdlib_pipeline_tags(handle_.get(), out.data(), n, &n, nullptr, nullptr));
        out.resize(n);
        return out;
    }}

    [[nodiscard]] std::vector<PdTagDetection> april_tags_on(std::string_view port) const {{
        std::string p(port);
        PdTagDetection stack[16];
        size_t n = 0;
        detail::check_rc(pdlib_pipeline_tags_on(handle_.get(), p.c_str(), stack, 16, &n, nullptr, nullptr));
        if (n <= 16) {{
            return std::vector<PdTagDetection>(stack, stack + n);
        }}
        std::vector<PdTagDetection> out(n);
        detail::check_rc(pdlib_pipeline_tags_on(handle_.get(), p.c_str(), out.data(), n, &n, nullptr, nullptr));
        out.resize(n);
        return out;
    }}

    [[nodiscard]] std::vector<double> output_f64_vec(std::string_view port) const {{
        std::string p(port);
        size_t n = 0;
        detail::check_rc(pdlib_pipeline_output_f64_vec(handle_.get(), p.c_str(), nullptr, 0, &n, nullptr));
        std::vector<double> out(n);
        if (n > 0) {{
            detail::check_rc(pdlib_pipeline_output_f64_vec(handle_.get(), p.c_str(), out.data(), n, &n, nullptr));
            out.resize(n);
        }}
        return out;
    }}

    [[nodiscard]] std::string ports_json() const {{
        size_t len = 0;
        detail::check_rc(pdlib_pipeline_ports_json(handle_.get(), nullptr, 0, &len));
        std::string buf(len + 1, '\0');
        detail::check_rc(pdlib_pipeline_ports_json(handle_.get(), buf.data(), buf.size(), &len));
        buf.resize(len);
        return buf;
    }}

    void set_param_json(std::string_view key, std::string_view value_json) const {{
        detail::check_rc(pdlib_pipeline_set_param_json(
            handle_.get(), std::string(key).c_str(), std::string(value_json).c_str()
        ));
    }}

    void activate() const {{ detail::check_rc(pdlib_pipeline_activate(handle_.get())); }}
    void trigger_json(std::string_view topic, std::string_view value_json = "true") const {{
        detail::check_rc(pdlib_pipeline_trigger_json(
            handle_.get(), std::string(topic).c_str(), std::string(value_json).c_str()
        ));
    }}
    [[nodiscard]] bool has_tag(int32_t id) const {{ return pdlib_pipeline_has_tag(handle_.get(), id) == 1; }}
    [[nodiscard]] bool is_connected() const {{ return pdlib_pipeline_is_connected(handle_.get()) == 1; }}
    [[nodiscard]] SignalHandle pose_signal() const {{ return SignalHandle(pdlib_signal_from_pipeline_pose(handle_.get())); }}
    [[nodiscard]] SignalHandle output_signal(std::string_view port) const {{
        return SignalHandle(pdlib_signal_from_pipeline_output(handle_.get(), std::string(port).c_str()));
    }}

private:
    std::shared_ptr<PdPipeline> handle_;
}};

/// First-class HeliOS Raze / ESP32 vision board handle (zero required connect()).
class Raze {{
public:
    explicit Raze(std::string_view target)
        : handle_(pdlib_raze_new(std::string(target).c_str()), &pdlib_raze_free) {{
        if (!handle_) {{
            throw std::runtime_error(pdlib_last_error());
        }}
    }}

    [[nodiscard]] Pipeline pipeline(std::string_view name) const {{
        return Pipeline(pdlib_raze_pipeline(handle_.get(), std::string(name).c_str()));
    }}

    [[nodiscard]] PoseEstimate robot_pose() const {{
        PdPoseEstimate c{{}};
        detail::check_rc(pdlib_raze_pose(handle_.get(), &c));
        return detail::from_c(c);
    }}

    [[nodiscard]] std::vector<PdTagDetection> april_tags() const {{
        PdTagDetection stack[16];
        size_t n = 0;
        detail::check_rc(pdlib_raze_tags(handle_.get(), stack, 16, &n, nullptr, nullptr));
        if (n <= 16) {{
            return std::vector<PdTagDetection>(stack, stack + n);
        }}
        std::vector<PdTagDetection> out(n);
        detail::check_rc(pdlib_raze_tags(handle_.get(), out.data(), n, &n, nullptr, nullptr));
        out.resize(n);
        return out;
    }}

    [[nodiscard]] bool has_tag(int32_t id) const {{ return pdlib_raze_has_tag(handle_.get(), id) == 1; }}
    void switch_pipeline(std::string_view name) const {{
        detail::check_rc(pdlib_raze_switch_pipeline(handle_.get(), std::string(name).c_str()));
    }}
    void set_mount(const Transform3d &m) const {{
        PdTransform3d c{{
            {{m.translation.x, m.translation.y, m.translation.z}},
            {{m.rotation.w, m.rotation.x, m.rotation.y, m.rotation.z}},
        }};
        detail::check_rc(pdlib_raze_set_mount(handle_.get(), &c));
    }}
    [[nodiscard]] bool is_connected() const {{ return pdlib_raze_is_connected(handle_.get()) == 1; }}
    [[nodiscard]] bool wait_connected(uint32_t timeout_ms) const {{
        return pdlib_raze_wait_connected(handle_.get(), timeout_ms) == 1;
    }}

private:
    std::unique_ptr<PdRaze, decltype(&pdlib_raze_free)> handle_{{nullptr, &pdlib_raze_free}};
}};

using VisionCamera = Raze;

class ImuSignal {{
public:
    explicit ImuSignal(std::shared_ptr<PdImu> imu) : imu_(std::move(imu)) {{}}

    ImuSignal &Refresh() {{
        PdImuSample c{{}};
        detail::check_rc(pdlib_imu_sample(imu_.get(), &c));
        latest_ = detail::from_c(c);
        updated_ = latest_.sequence > last_seq_;
        last_seq_ = latest_.sequence;
        refreshed_ = true;
        return *this;
    }}
    ImuSignal &refresh() {{ return Refresh(); }}

    [[nodiscard]] ImuSample Get() const {{ return refreshed_ ? latest_ : peek(); }}
    [[nodiscard]] ImuSample GetOrThrow(double max_age_s = -1.0) const {{
        auto cur = Get();
        detail::require_fresh(cur.status, cur.age_s, max_age_s, "imu");
        return cur;
    }}
    [[nodiscard]] double AgeSeconds() const noexcept {{ return Get().age_s; }}
    [[nodiscard]] bool IsPresent() const noexcept {{ return Get().sequence > 0; }}
    [[nodiscard]] bool IsFresh(double max_age_s = 0.25) const noexcept {{
        auto cur = Get();
        return cur.status == SignalStatus::Ok && cur.age_s <= max_age_s;
    }}
    [[nodiscard]] bool HasUpdated() const noexcept {{ return refreshed_ ? updated_ : (peek().sequence > last_seq_); }}
    [[nodiscard]] uint64_t Sequence() const noexcept {{ return Get().sequence; }}

private:
    [[nodiscard]] ImuSample peek() const {{
        PdImuSample c{{}};
        detail::check_rc(pdlib_imu_sample(imu_.get(), &c));
        return detail::from_c(c);
    }}

    std::shared_ptr<PdImu> imu_;
    ImuSample latest_{{}};
    uint64_t last_seq_{{0}};
    bool updated_{{false}};
    bool refreshed_{{false}};
}};

class Imu {{
public:
    explicit Imu(std::string_view target)
        : handle_(pdlib_imu_new(std::string(target).c_str()), &pdlib_imu_free) {{
        if (!handle_) {{
            throw std::runtime_error(pdlib_last_error());
        }}
    }}

    [[nodiscard]] ImuSignal Sample() const {{ return ImuSignal(handle_); }}
    [[nodiscard]] ImuSignal sample() const {{ return Sample(); }}

    void zero_yaw() const {{ detail::check_rc(pdlib_imu_zero_yaw(handle_.get())); }}
    [[nodiscard]] bool is_connected() const {{ return pdlib_imu_is_connected(handle_.get()) == 1; }}
    [[nodiscard]] SignalHandle sample_signal() const {{ return SignalHandle(pdlib_signal_from_imu(handle_.get())); }}

private:
    std::shared_ptr<PdImu> handle_;
}};

class LedRing {{
public:
    explicit LedRing(std::string_view target)
        : handle_(pdlib_led_new(std::string(target).c_str()), &pdlib_led_free) {{
        if (!handle_) {{
            throw std::runtime_error(pdlib_last_error());
        }}
    }}

    void set_solid(uint8_t r, uint8_t g, uint8_t b) const {{
        PdLedPattern p{{PDLIB_LED_SOLID, r, g, b, 0, 0.0}};
        detail::check_rc(pdlib_led_set(handle_.get(), &p));
    }}
    void set_breathe(uint8_t r, uint8_t g, uint8_t b, double period_s) const {{
        PdLedPattern p{{PDLIB_LED_BREATHE, r, g, b, 0, period_s}};
        detail::check_rc(pdlib_led_set(handle_.get(), &p));
    }}
    void set_rainbow(double speed_hz) const {{
        PdLedPattern p{{PDLIB_LED_RAINBOW, 0, 0, 0, 0, speed_hz}};
        detail::check_rc(pdlib_led_set(handle_.get(), &p));
    }}
    void set_chase(uint8_t r, uint8_t g, uint8_t b, double speed_hz) const {{
        PdLedPattern p{{PDLIB_LED_CHASE, r, g, b, 0, speed_hz}};
        detail::check_rc(pdlib_led_set(handle_.get(), &p));
    }}
    void set_blink(uint8_t r, uint8_t g, uint8_t b, double period_s) const {{
        PdLedPattern p{{PDLIB_LED_BLINK, r, g, b, 0, period_s}};
        detail::check_rc(pdlib_led_set(handle_.get(), &p));
    }}
    void play_animation(
        std::string_view animation,
        std::string_view mode = "queue",
        uint8_t priority = 50,
        uint32_t duration_ms = 0
    ) const {{
        detail::check_rc(pdlib_led_play_animation(
            handle_.get(),
            std::string(animation).c_str(),
            std::string(mode).c_str(),
            priority,
            duration_ms
        ));
    }}
    void release() const {{ detail::check_rc(pdlib_led_release(handle_.get())); }}
    [[nodiscard]] std::string animations_json() const {{
        size_t len = 0;
        detail::check_rc(pdlib_led_animations_json(handle_.get(), nullptr, 0, &len));
        std::string buf(len + 1, '\0');
        detail::check_rc(pdlib_led_animations_json(handle_.get(), buf.data(), buf.size(), &len));
        buf.resize(len);
        return buf;
    }}
    void off() const {{ detail::check_rc(pdlib_led_off(handle_.get())); }}
    void set_brightness(double b) const {{ detail::check_rc(pdlib_led_set_brightness(handle_.get(), b)); }}
    [[nodiscard]] double brightness() const {{ return pdlib_led_brightness(handle_.get()); }}

private:
    std::unique_ptr<PdLedRing, decltype(&pdlib_led_free)> handle_{{nullptr, &pdlib_led_free}};
}};

class ScalarSignal {{
public:
    ScalarSignal(std::shared_ptr<PdSensor> sensor, std::string field)
        : sensor_(std::move(sensor)), field_(std::move(field)) {{}}

    ScalarSignal &Refresh() {{
        detail::check_rc(pdlib_sensor_scalar(sensor_.get(), field_.c_str(), &latest_));
        updated_ = latest_.sequence > last_seq_;
        last_seq_ = latest_.sequence;
        refreshed_ = true;
        return *this;
    }}
    ScalarSignal &refresh() {{ return Refresh(); }}

    [[nodiscard]] double Get() const {{ return peek_or_cached().value; }}
    [[nodiscard]] double GetOrThrow(double max_age_s = -1.0) const {{
        auto cur = peek_or_cached();
        detail::require_fresh(static_cast<SignalStatus>(cur.status), cur.age_s, max_age_s, field_);
        return cur.value;
    }}
    [[nodiscard]] double AgeSeconds() const noexcept {{ return peek_or_cached().age_s; }}
    [[nodiscard]] bool IsPresent() const noexcept {{ return peek_or_cached().sequence > 0; }}
    [[nodiscard]] bool HasUpdated() const noexcept {{ return refreshed_ ? updated_ : (peek().sequence > last_seq_); }}
    [[nodiscard]] uint64_t Sequence() const noexcept {{ return peek_or_cached().sequence; }}

private:
    [[nodiscard]] PdScalarSample peek() const {{
        PdScalarSample out{{}};
        detail::check_rc(pdlib_sensor_scalar(sensor_.get(), field_.c_str(), &out));
        return out;
    }}
    [[nodiscard]] PdScalarSample peek_or_cached() const {{ return refreshed_ ? latest_ : peek(); }}

    std::shared_ptr<PdSensor> sensor_;
    std::string field_;
    PdScalarSample latest_{{}};
    uint64_t last_seq_{{0}};
    bool updated_{{false}};
    bool refreshed_{{false}};
}};

class Sensor {{
public:
    explicit Sensor(std::string_view target)
        : handle_(pdlib_sensor_new(std::string(target).c_str()), &pdlib_sensor_free) {{
        if (!handle_) {{
            throw std::runtime_error(pdlib_last_error());
        }}
    }}

    [[nodiscard]] ScalarSignal Scalar(std::string_view field) const {{
        return ScalarSignal(handle_, std::string(field));
    }}
    [[nodiscard]] ScalarSignal scalar(std::string_view field) const {{ return Scalar(field); }}

    [[nodiscard]] SignalHandle scalar_signal(std::string_view field) const {{
        return SignalHandle(pdlib_signal_from_sensor_scalar(handle_.get(), std::string(field).c_str()));
    }}

private:
    std::shared_ptr<PdSensor> handle_;
}};

class SimCamera {{
public:
    explicit SimCamera(std::string_view target)
        : target_(target),
          handle_(pdlib_sim_camera_new(target_.c_str()), &pdlib_sim_camera_free) {{
        if (!handle_) {{
            throw std::runtime_error(pdlib_last_error());
        }}
    }}

    [[nodiscard]] Raze raze() const {{ return Raze(target_); }}

    void set_robot_pose(
        double x, double y, double z, double qw, double qx, double qy, double qz
    ) const {{
        detail::check_rc(pdlib_sim_camera_set_robot_pose(handle_.get(), x, y, z, qw, qx, qy, qz));
    }}
    void set_robot_pose(const Pose3d &p) const {{
        set_robot_pose(
            p.translation.x, p.translation.y, p.translation.z,
            p.rotation.w, p.rotation.x, p.rotation.y, p.rotation.z
        );
    }}

    void set_camera_pose(
        double x, double y, double z, double qw, double qx, double qy, double qz
    ) const {{
        detail::check_rc(pdlib_sim_camera_set_camera_pose(handle_.get(), x, y, z, qw, qx, qy, qz));
    }}
    void set_camera_pose(const Pose3d &p) const {{
        set_camera_pose(
            p.translation.x, p.translation.y, p.translation.z,
            p.rotation.w, p.rotation.x, p.rotation.y, p.rotation.z
        );
    }}
    void set_camera_mount(const Transform3d &t) const {{
        set_camera_pose(
            t.translation.x, t.translation.y, t.translation.z,
            t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z
        );
    }}

    void set_sensor_config(
        uint32_t width,
        uint32_t height,
        double fps,
        double hfov_deg,
        std::string_view lens_model = "pinhole",
        double exposure_us = 1500.0,
        double gain_db = 0.0,
        std::string_view scene = "frc2026_rebuilt"
    ) const {{
        std::string lens(lens_model);
        std::string sc(scene);
        detail::check_rc(pdlib_sim_camera_set_sensor_config(
            handle_.get(), width, height, fps, hfov_deg, lens.c_str(), exposure_us, gain_db, sc.c_str()
        ));
    }}

    [[nodiscard]] bool is_connected() const {{ return pdlib_sim_camera_is_connected(handle_.get()) == 1; }}
    [[nodiscard]] bool wait_connected(uint32_t timeout_ms = 2000) const {{
        return pdlib_sim_camera_wait_connected(handle_.get(), timeout_ms) == 1;
    }}

private:
    friend class ManagedSimCamera;
    SimCamera(std::string target, PdSimCamera *raw)
        : target_(std::move(target)), handle_(raw, &pdlib_sim_camera_free) {{
        if (!handle_) {{
            throw std::runtime_error(pdlib_last_error());
        }}
    }}

    std::string target_;
    std::unique_ptr<PdSimCamera, decltype(&pdlib_sim_camera_free)> handle_{{nullptr, &pdlib_sim_camera_free}};
}};

class ManagedSimCamera {{
public:
    static ManagedSimCamera launch(
        std::string_view name = "sim-cam-1",
        std::string_view bundle_path = "",
        std::string_view scene = "frc2026",
        uint32_t width = 1280,
        uint32_t height = 800,
        double fps = 60.0,
        double hfov_deg = 75.0,
        std::string_view lens_model = "pinhole",
        uint32_t ready_timeout_ms = 15000
    ) {{
        std::string n(name);
        std::string bp(bundle_path);
        std::string sc(scene);
        std::string lm(lens_model);
        PdManagedSimCamera *raw = pdlib_sim_launch(
            n.c_str(),
            bp.empty() ? nullptr : bp.c_str(),
            sc.empty() ? nullptr : sc.c_str(),
            width,
            height,
            fps,
            hfov_deg,
            lm.empty() ? nullptr : lm.c_str(),
            ready_timeout_ms
        );
        if (!raw) {{
            throw std::runtime_error(pdlib_last_error());
        }}
        return ManagedSimCamera(raw);
    }}

    [[nodiscard]] std::string orion_addr() const {{
        return read_str(&pdlib_sim_managed_orion_addr);
    }}
    [[nodiscard]] std::string http_url() const {{
        return read_str(&pdlib_sim_managed_http_url);
    }}
    [[nodiscard]] std::string sim_url() const {{
        return read_str(&pdlib_sim_managed_sim_url);
    }}

    [[nodiscard]] SimCamera camera() const {{
        return SimCamera(orion_addr(), pdlib_sim_managed_camera(handle_.get()));
    }}
    [[nodiscard]] Raze raze() const {{ return Raze(orion_addr()); }}

    void set_robot_pose(
        double x, double y, double z, double qw, double qx, double qy, double qz
    ) const {{
        camera().set_robot_pose(x, y, z, qw, qx, qy, qz);
    }}
    void set_robot_pose(const Pose3d &p) const {{ camera().set_robot_pose(p); }}
    void set_camera_pose(
        double x, double y, double z, double qw, double qx, double qy, double qz
    ) const {{
        camera().set_camera_pose(x, y, z, qw, qx, qy, qz);
    }}
    void set_camera_pose(const Pose3d &p) const {{ camera().set_camera_pose(p); }}
    void set_sensor_config(
        uint32_t width,
        uint32_t height,
        double fps,
        double hfov_deg,
        std::string_view lens_model = "pinhole",
        double exposure_us = 1500.0,
        double gain_db = 0.0,
        std::string_view scene = "frc2026"
    ) const {{
        camera().set_sensor_config(width, height, fps, hfov_deg, lens_model, exposure_us, gain_db, scene);
    }}

    void stop() {{
        if (handle_) {{
            detail::check_rc(pdlib_sim_managed_stop(handle_.get()));
        }}
    }}

private:
    explicit ManagedSimCamera(PdManagedSimCamera *raw)
        : handle_(raw, &pdlib_sim_managed_free) {{}}

    [[nodiscard]] std::string read_str(
        int32_t (*fn)(const PdManagedSimCamera *, char *, size_t, size_t *)
    ) const {{
        size_t len = 0;
        detail::check_rc(fn(handle_.get(), nullptr, 0, &len));
        std::string out(len + 1, '\0');
        detail::check_rc(fn(handle_.get(), out.data(), out.size(), &len));
        out.resize(len);
        return out;
    }}

    std::unique_ptr<PdManagedSimCamera, decltype(&pdlib_sim_managed_free)> handle_{{
        nullptr, &pdlib_sim_managed_free
    }};
}};

namespace sim {{

inline void use_simulated() {{ detail::check_rc(pdlib_use_simulated()); }}
inline void use_live() {{ detail::check_rc(pdlib_use_live()); }}

inline void inject_pose(std::string_view target, std::string_view pipeline, const PoseEstimate &est) {{
    PdPoseEstimate c{{}};
    c.pose.translation = {{est.pose.translation.x, est.pose.translation.y, est.pose.translation.z}};
    c.pose.rotation = {{est.pose.rotation.w, est.pose.rotation.x, est.pose.rotation.y, est.pose.rotation.z}};
    c.timestamp_ns = est.timestamp_ns;
    c.latency_s = est.latency_s;
    c.avg_tag_dist_m = est.avg_tag_dist_m;
    c.avg_tag_area = est.avg_tag_area;
    c.ambiguity = est.ambiguity;
    for (size_t i = 0; i < 6; ++i) {{
        c.std_devs[i] = est.std_devs[i];
    }}
    c.tag_count = est.tag_count;
    detail::check_rc(pdlib_sim_inject_pose(std::string(target).c_str(), std::string(pipeline).c_str(), &c));
}}

inline void inject_tags(
    std::string_view target,
    std::string_view pipeline,
    const std::vector<PdTagDetection> &tags,
    uint64_t timestamp_ns = 0
) {{
    detail::check_rc(pdlib_sim_inject_tags(
        std::string(target).c_str(),
        std::string(pipeline).c_str(),
        tags.data(),
        tags.size(),
        timestamp_ns
    ));
}}

inline void inject_port_json(
    std::string_view target,
    std::string_view pipeline,
    std::string_view port,
    std::string_view value_json,
    uint64_t timestamp_ns = 0
) {{
    detail::check_rc(pdlib_sim_inject_port_json(
        std::string(target).c_str(),
        std::string(pipeline).c_str(),
        std::string(port).c_str(),
        std::string(value_json).c_str(),
        timestamp_ns
    ));
}}

inline void inject_imu(std::string_view target, const ImuSample &s) {{
    PdImuSample c{{}};
    c.orientation = {{s.orientation.w, s.orientation.x, s.orientation.y, s.orientation.z}};
    c.accel = {{s.accel.x, s.accel.y, s.accel.z}};
    c.gyro = {{s.gyro.x, s.gyro.y, s.gyro.z}};
    c.mag = {{s.mag.x, s.mag.y, s.mag.z}};
    c.roll_rad = s.roll_rad;
    c.pitch_rad = s.pitch_rad;
    c.yaw_rad = s.yaw_rad;
    c.temperature_c = s.temperature_c;
    c.rate_hz = s.rate_hz;
    c.timestamp_ns = s.timestamp_ns;
    detail::check_rc(pdlib_sim_inject_imu(std::string(target).c_str(), &c));
}}

inline void inject_scalar(
    std::string_view target,
    std::string_view field,
    double value,
    uint64_t timestamp_ns = 0
) {{
    detail::check_rc(pdlib_sim_inject_scalar(
        std::string(target).c_str(), std::string(field).c_str(), value, timestamp_ns
    ));
}}

[[nodiscard]] inline std::string locate_bundle(std::string_view explicit_path = "") {{
    std::string ep(explicit_path);
    const char *ep_c = ep.empty() ? nullptr : ep.c_str();
    size_t len = 0;
    detail::check_rc(pdlib_sim_locate_bundle(ep_c, nullptr, 0, &len));
    std::string out(len + 1, '\0');
    detail::check_rc(pdlib_sim_locate_bundle(ep_c, out.data(), out.size(), &len));
    out.resize(len);
    return out;
}}

[[nodiscard]] inline std::string download_release_bundle(
    std::string_view version, std::string_view dest_dir = ""
) {{
    std::string ver(version);
    std::string dest(dest_dir);
    const char *dest_c = dest.empty() ? nullptr : dest.c_str();
    size_t len = 0;
    detail::check_rc(pdlib_sim_download_release_bundle(ver.c_str(), dest_c, nullptr, 0, &len));
    std::string out(len + 1, '\0');
    detail::check_rc(pdlib_sim_download_release_bundle(ver.c_str(), dest_c, out.data(), out.size(), &len));
    out.resize(len);
    return out;
}}

}} // namespace sim

}} // namespace pdlib
"#
    )
}

fn emit_wpilib_geom_hpp() -> String {
    format!(
        r#"// {GENERATED_BANNER}
// Optional pure value-type conversions between PDLib SI+FLU geometry and WPILib geometry.
// Contains ZERO WPILib wrapper or proxy classes: pass converted poses directly to WPILib yourself.
#pragma once

#include <pdlib/pdlib.hpp>

#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/math/geometry/Quaternion.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/geometry/Rotation3d.hpp>
#include <wpi/math/geometry/Transform3d.hpp>
#include <wpi/math/geometry/Translation3d.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/time.hpp>

namespace pdlib::wpilib {{

[[nodiscard]] inline wpi::math::Rotation3d to_rotation3d(const Quaternion &q) noexcept {{
    return wpi::math::Rotation3d(wpi::math::Quaternion(q.w, q.x, q.y, q.z));
}}

[[nodiscard]] inline wpi::math::Pose3d to_pose3d(const Pose3d &p) noexcept {{
    return wpi::math::Pose3d(
        wpi::math::Translation3d(
            wpi::units::meter_t{{p.translation.x}},
            wpi::units::meter_t{{p.translation.y}},
            wpi::units::meter_t{{p.translation.z}}
        ),
        to_rotation3d(p.rotation)
    );
}}

[[nodiscard]] inline wpi::math::Pose2d to_pose2d(const Pose3d &p) noexcept {{
    return wpi::math::Pose2d(
        wpi::units::meter_t{{p.translation.x}},
        wpi::units::meter_t{{p.translation.y}},
        wpi::math::Rotation2d(wpi::units::radian_t{{p.yaw_rad()}})
    );
}}

[[nodiscard]] inline wpi::math::Transform3d to_transform3d(const Transform3d &t) noexcept {{
    return wpi::math::Transform3d(
        wpi::math::Translation3d(
            wpi::units::meter_t{{t.translation.x}},
            wpi::units::meter_t{{t.translation.y}},
            wpi::units::meter_t{{t.translation.z}}
        ),
        to_rotation3d(t.rotation)
    );
}}

[[nodiscard]] inline wpi::units::second_t to_timestamp(const PoseEstimate &est) noexcept {{
    return wpi::units::second_t{{est.timestamp_s()}};
}}

[[nodiscard]] inline Pose3d from_pose3d(const wpi::math::Pose3d &p) noexcept {{
    const auto q = p.Rotation().GetQuaternion();
    return Pose3d{{
        Vec3{{p.X().value(), p.Y().value(), p.Z().value()}},
        Quaternion{{q.W(), q.X(), q.Y(), q.Z()}},
    }};
}}

[[nodiscard]] inline Pose3d from_pose2d(const wpi::math::Pose2d &p) noexcept {{
    return from_pose3d(wpi::math::Pose3d(p));
}}

[[nodiscard]] inline Transform3d from_transform3d(const wpi::math::Transform3d &t) noexcept {{
    const auto q = t.Rotation().GetQuaternion();
    return Transform3d{{
        Vec3{{t.X().value(), t.Y().value(), t.Z().value()}},
        Quaternion{{q.W(), q.X(), q.Y(), q.Z()}},
    }};
}}

}} // namespace pdlib::wpilib
"#
    )
}

fn emit_cmake() -> String {
    format!(
        r#"# {GENERATED_BANNER}
cmake_minimum_required(VERSION 3.20)
project(PDLib VERSION {PACKAGE_VERSION} LANGUAGES C CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

option(PDLIB_INSTALL "Generate install targets for PDLib C++ headers and CMake config" ON)

# Optional path to prebuilt libpdlib shared/static library directory
set(PDLIB_LIB_DIR "" CACHE PATH "Directory containing libpdlib.so / libpdlib.dylib / pdlib.dll")

find_library(PDLIB_NATIVE_LIBRARY
    NAMES pdlib
    HINTS
        "${{PDLIB_LIB_DIR}}"
        "${{CMAKE_CURRENT_SOURCE_DIR}}/../../target/release"
        "${{CMAKE_CURRENT_SOURCE_DIR}}/../../target/debug"
)

add_library(pdlib INTERFACE)
add_library(PDLib::pdlib ALIAS pdlib)
add_library(pdlib::pdlib ALIAS pdlib)

target_compile_features(pdlib INTERFACE cxx_std_20)
target_include_directories(pdlib INTERFACE
    $<BUILD_INTERFACE:${{CMAKE_CURRENT_SOURCE_DIR}}/include>
    $<BUILD_INTERFACE:${{CMAKE_CURRENT_SOURCE_DIR}}/../c/include>
    $<INSTALL_INTERFACE:${{CMAKE_INSTALL_INCLUDEDIR}}>
)

if(PDLIB_NATIVE_LIBRARY)
    target_link_libraries(pdlib INTERFACE "${{PDLIB_NATIVE_LIBRARY}}")
endif()

if(PDLIB_INSTALL)
    install(TARGETS pdlib
        EXPORT PDLibTargets
    )
    install(DIRECTORY
        "${{CMAKE_CURRENT_SOURCE_DIR}}/include/"
        "${{CMAKE_CURRENT_SOURCE_DIR}}/../c/include/"
        DESTINATION "${{CMAKE_INSTALL_INCLUDEDIR}}"
    )
    install(EXPORT PDLibTargets
        FILE PDLibTargets.cmake
        NAMESPACE PDLib::
        DESTINATION "${{CMAKE_INSTALL_LIBDIR}}/cmake/PDLib"
    )
    configure_package_config_file(
        "${{CMAKE_CURRENT_SOURCE_DIR}}/cmake/PDLibConfig.cmake.in"
        "${{CMAKE_CURRENT_BINARY_DIR}}/PDLibConfig.cmake"
        INSTALL_DESTINATION "${{CMAKE_INSTALL_LIBDIR}}/cmake/PDLib"
    )
    write_basic_package_version_file(
        "${{CMAKE_CURRENT_BINARY_DIR}}/PDLibConfigVersion.cmake"
        VERSION ${{PROJECT_VERSION}}
        COMPATIBILITY SameMajorVersion
    )
    install(FILES
        "${{CMAKE_CURRENT_BINARY_DIR}}/PDLibConfig.cmake"
        "${{CMAKE_CURRENT_BINARY_DIR}}/PDLibConfigVersion.cmake"
        DESTINATION "${{CMAKE_INSTALL_LIBDIR}}/cmake/PDLib"
    )
endif()
"#
    )
}

fn emit_cmake_config_in() -> String {
    format!(
        r#"# {GENERATED_BANNER}
@PACKAGE_INIT@

include("${{CMAKE_CURRENT_LIST_DIR}}/PDLibTargets.cmake")

check_required_components(PDLib)
"#
    )
}
