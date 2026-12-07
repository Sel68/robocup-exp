#include "ball_tracker.hpp"

#include <cmath>
#include <stdexcept>

namespace ssl {
namespace {

constexpr double kTwoPi = 2.0 * kPi;

void validateField(const FieldDimensions& field) {
    if (!std::isfinite(field.half_length_m) || !std::isfinite(field.half_width_m) ||
        field.half_length_m <= 0.0 || field.half_width_m <= 0.0) {
        throw std::invalid_argument("field dimensions must be positive and finite");
    }
}

void validateConfig(const TrackerConfig& config) {
    validateField(config.field);
    if (!std::isfinite(config.field_margin_m) ||
        !std::isfinite(config.min_confidence) ||
        !std::isfinite(config.max_jump_distance_m) ||
        !std::isfinite(config.stale_timeout_s) ||
        !std::isfinite(config.smoothing_alpha)) {
        throw std::invalid_argument("tracker configuration values must be finite");
    }
    if (config.min_confidence < 0.0 || config.min_confidence > 1.0) {
        throw std::invalid_argument("min_confidence must be in [0.0, 1.0]");
    }
    if (config.max_jump_distance_m <= 0.0) {
        throw std::invalid_argument("max_jump_distance_m must be positive");
    }
    if (config.stale_timeout_s <= 0.0) {
        throw std::invalid_argument("stale_timeout_s must be positive");
    }
    if (config.smoothing_alpha <= 0.0 || config.smoothing_alpha > 1.0) {
        throw std::invalid_argument("smoothing_alpha must be in (0.0, 1.0]");
    }
}

}  // namespace

double normalizeAngle(double angle_rad) {
    if (!std::isfinite(angle_rad)) {
        throw std::invalid_argument("angle_rad must be finite");
    }
    double wrapped = std::fmod(angle_rad + kPi, kTwoPi);
    if (wrapped < 0.0) {
        wrapped += kTwoPi;
    }
    wrapped -= kPi;
    if (wrapped <= -kPi) {
        wrapped += kTwoPi;
    }
    return wrapped;
}

double shortestAngularDiff(double from_rad, double to_rad) {
    if (!std::isfinite(from_rad) || !std::isfinite(to_rad)) {
        throw std::invalid_argument("angles must be finite");
    }
    return normalizeAngle(to_rad - from_rad);
}

bool isInsideField(Point2D p, const FieldDimensions& field, double margin_m) {
    validateField(field);
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(margin_m)) {
        throw std::invalid_argument("point and margin must be finite");
    }
    return std::abs(p.x) <= field.half_length_m + margin_m &&
           std::abs(p.y) <= field.half_width_m + margin_m;
}

Point2D clampToField(Point2D p, const FieldDimensions& field) {
    validateField(field);
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
        throw std::invalid_argument("point coordinates must be finite");
    }
    auto clampVal = [](double v, double limit) {
        if (v < -limit) {
            return -limit;
        }
        if (v > limit) {
            return limit;
        }
        return v;
    };
    return Point2D{
        clampVal(p.x, field.half_length_m),
        clampVal(p.y, field.half_width_m),
    };
}

BallTracker::BallTracker(const TrackerConfig& config) : config_(config) {
    validateConfig(config_);
}

void BallTracker::reset() {
    has_state_ = false;
    position_ = Point2D{};
    velocity_ = Point2D{};
    last_timestamp_s_ = 0.0;
    consecutive_rejects_ = 0;
}

UpdateStatus BallTracker::update(const BallObservation& obs) {
    if (!std::isfinite(obs.timestamp_s) ||
        !std::isfinite(obs.position.x) ||
        !std::isfinite(obs.position.y) ||
        !std::isfinite(obs.confidence)) {
        throw std::invalid_argument("observation values must be finite");
    }
    if (obs.confidence < 0.0 || obs.confidence > 1.0) {
        throw std::invalid_argument("observation confidence must be in [0.0, 1.0]");
    }

    if (obs.confidence < config_.min_confidence) {
        return UpdateStatus::LowConfidence;
    }

    if (!isInsideField(obs.position, config_.field, config_.field_margin_m)) {
        return UpdateStatus::OutOfBounds;
    }

    if (has_state_ && obs.timestamp_s <= last_timestamp_s_) {
        return UpdateStatus::StaleTimestamp;
    }

    if (!has_state_ || (obs.timestamp_s - last_timestamp_s_) > config_.stale_timeout_s) {
        has_state_ = true;
        position_ = obs.position;
        velocity_ = Point2D{0.0, 0.0};
        last_timestamp_s_ = obs.timestamp_s;
        consecutive_rejects_ = 0;
        return UpdateStatus::Accepted;
    }

    const double dx = obs.position.x - position_.x;
    const double dy = obs.position.y - position_.y;
    if (std::hypot(dx, dy) > config_.max_jump_distance_m) {
        ++consecutive_rejects_;
        return UpdateStatus::OutlierRejected;
    }

    const double dt = obs.timestamp_s - last_timestamp_s_;
    const double alpha = config_.smoothing_alpha;
    const double new_x = alpha * obs.position.x + (1.0 - alpha) * position_.x;
    const double new_y = alpha * obs.position.y + (1.0 - alpha) * position_.y;

    velocity_ = Point2D{
        (new_x - position_.x) / dt,
        (new_y - position_.y) / dt,
    };
    position_ = Point2D{new_x, new_y};
    last_timestamp_s_ = obs.timestamp_s;
    consecutive_rejects_ = 0;
    return UpdateStatus::Accepted;
}

std::optional<BallState> BallTracker::estimateAt(double query_timestamp_s) const {
    if (!std::isfinite(query_timestamp_s)) {
        throw std::invalid_argument("query_timestamp_s must be finite");
    }
    if (!has_state_) {
        return std::nullopt;
    }
    const double dt = query_timestamp_s - last_timestamp_s_;
    if (dt < 0.0 || dt > config_.stale_timeout_s) {
        return std::nullopt;
    }
    return BallState{
        Point2D{position_.x + velocity_.x * dt, position_.y + velocity_.y * dt},
        velocity_,
        query_timestamp_s,
    };
}

bool BallTracker::hasEstimate() const {
    return has_state_;
}

std::size_t BallTracker::consecutiveRejects() const {
    return consecutive_rejects_;
}

const TrackerConfig& BallTracker::config() const {
    return config_;
}

}  // namespace ssl
