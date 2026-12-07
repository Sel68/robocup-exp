#pragma once

#include <cstddef>
#include <optional>

namespace ssl {

inline constexpr double kPi = 3.14159265358979323846;

struct Point2D {
    double x{0.0};
    double y{0.0};
};

struct FieldDimensions {
    double half_length_m{4.5};
    double half_width_m{3.0};
};

/**
 * Normalize an angle in radians into the half-open interval (-pi, pi].
 * Specifically, -pi wraps to +pi.
 * Throws std::invalid_argument if angle_rad is NaN or infinite.
 */
double normalizeAngle(double angle_rad);

/**
 * Return the signed shortest angular difference delta in (-pi, pi] from
 * `from_rad` to `to_rad`, such that normalizeAngle(from_rad + delta) equals
 * normalizeAngle(to_rad).
 * Throws std::invalid_argument if either angle is NaN or infinite.
 */
double shortestAngularDiff(double from_rad, double to_rad);

/**
 * Check whether point `p` lies inside or on the boundary of `field` expanded
 * by `margin_m` on each side:
 *   |p.x| <= field.half_length_m + margin_m &&
 *   |p.y| <= field.half_width_m  + margin_m
 * Negative `margin_m` shrinks the valid region.
 * Throws std::invalid_argument if inputs are non-finite or field dimensions
 * are non-positive.
 */
bool isInsideField(Point2D p, const FieldDimensions& field, double margin_m = 0.0);

/**
 * Clamp `p` to [-field.half_length_m, field.half_length_m] x
 *              [-field.half_width_m,  field.half_width_m].
 * Throws std::invalid_argument if inputs are non-finite or field dimensions
 * are non-positive.
 */
Point2D clampToField(Point2D p, const FieldDimensions& field);

struct TrackerConfig {
    FieldDimensions field{};
    double field_margin_m{0.2};
    double min_confidence{0.3};
    double max_jump_distance_m{1.5};
    double stale_timeout_s{0.5};
    double smoothing_alpha{0.6};
};

struct BallObservation {
    double timestamp_s{0.0};
    Point2D position{};
    double confidence{1.0};
};

struct BallState {
    Point2D position{};
    Point2D velocity{};
    double timestamp_s{0.0};
};

enum class UpdateStatus {
    Accepted,
    LowConfidence,
    OutOfBounds,
    StaleTimestamp,
    OutlierRejected
};

/**
 * Stateful exponential-smoothing ball tracker for RoboCup SSL vision detections.
 */
class BallTracker {
public:
    /**
     * Construct a tracker with the given configuration.
     * Throws std::invalid_argument if:
     *   - field dimensions are non-positive or non-finite
     *   - field_margin_m, max_jump_distance_m, stale_timeout_s, smoothing_alpha,
     *     or min_confidence is non-finite
     *   - min_confidence is outside [0.0, 1.0]
     *   - max_jump_distance_m <= 0.0 or stale_timeout_s <= 0.0
     *   - smoothing_alpha <= 0.0 or smoothing_alpha > 1.0
     */
    explicit BallTracker(const TrackerConfig& config = TrackerConfig{});

    /**
     * Clear any tracked state, velocity, timestamp, and consecutive reject count.
     */
    void reset();

    /**
     * Process one vision observation in priority order:
     *  1. Validation: throws std::invalid_argument if timestamp, position, or
     *     confidence is non-finite, or confidence is outside [0.0, 1.0]. State
     *     is unchanged on throw.
     *  2. Confidence: if confidence < config.min_confidence, returns
     *     UpdateStatus::LowConfidence without modifying state.
     *  3. Bounds: if !isInsideField(position, config.field, config.field_margin_m),
     *     returns UpdateStatus::OutOfBounds without modifying state.
     *  4. Timestamp monotonicity: if hasEstimate() and timestamp_s <= last_timestamp,
     *     returns UpdateStatus::StaleTimestamp without modifying state.
     *  5. First observation or re-acquisition (when timestamp_s - last_timestamp >
     *     config.stale_timeout_s): sets position = obs.position, velocity = {0, 0},
     *     resets consecutiveRejects() to 0, updates last_timestamp, and returns
     *     UpdateStatus::Accepted.
     *  6. Outlier jump check: if Euclidean distance from current position to
     *     obs.position exceeds config.max_jump_distance_m, increments
     *     consecutiveRejects() without changing position, velocity, or
     *     last_timestamp, and returns UpdateStatus::OutlierRejected.
     *  7. Smooth update:
     *       dt      = obs.timestamp_s - last_timestamp
     *       new_pos = alpha * obs.position + (1 - alpha) * prev_pos
     *       vel     = (new_pos - prev_pos) / dt
     *     Updates position, velocity, last_timestamp, resets consecutiveRejects()
     *     to 0, and returns UpdateStatus::Accepted.
     */
    UpdateStatus update(const BallObservation& obs);

    /**
     * Predict ball state at `query_timestamp_s` using constant-velocity
     * extrapolation: position + velocity * (query_timestamp_s - last_timestamp).
     * Throws std::invalid_argument if query_timestamp_s is non-finite.
     * Returns std::nullopt if !hasEstimate(), query_timestamp_s < last_timestamp,
     * or (query_timestamp_s - last_timestamp) > config.stale_timeout_s.
     */
    std::optional<BallState> estimateAt(double query_timestamp_s) const;

    bool hasEstimate() const;
    std::size_t consecutiveRejects() const;
    const TrackerConfig& config() const;

private:
    TrackerConfig config_;
    bool has_state_{false};
    Point2D position_{};
    Point2D velocity_{};
    double last_timestamp_s_{0.0};
    std::size_t consecutive_rejects_{0};
};

}  // namespace ssl
