#include "ball_tracker.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

namespace {

using ssl::BallObservation;
using ssl::BallTracker;
using ssl::FieldDimensions;
using ssl::Point2D;
using ssl::TrackerConfig;
using ssl::UpdateStatus;

// Starter example: basic stateless test using EXPECT_NEAR
TEST(GeometryTest, NormalizeZeroIsZero) {
    EXPECT_NEAR(ssl::normalizeAngle(0.0), 0.0, 1e-9);
}

// Starter example: test fixture skeleton for BallTracker
class BallTrackerTest : public ::testing::Test {
protected:
    void SetUp() override {
        TrackerConfig cfg;
        cfg.field = FieldDimensions{4.5, 3.0};
        cfg.field_margin_m = 0.2;
        cfg.min_confidence = 0.3;
        cfg.max_jump_distance_m = 1.5;
        cfg.stale_timeout_s = 0.5;
        cfg.smoothing_alpha = 0.5;
        tracker_ = BallTracker(cfg);
    }

    BallTracker tracker_;
};

TEST_F(BallTrackerTest, InitiallyHasNoEstimate) {
    EXPECT_FALSE(tracker_.hasEstimate());
    EXPECT_EQ(tracker_.consecutiveRejects(), 0u);
    EXPECT_FALSE(tracker_.estimateAt(0.0).has_value());
}

// TODO: Add your tests below covering:
//  1. Geometry helpers (normalizeAngle, shortestAngularDiff, isInsideField, clampToField)
//  2. Parameterized tests (TEST_P + INSTANTIATE_TEST_SUITE_P)
//  3. BallTracker config validation (EXPECT_THROW)
//  4. BallTracker state transitions, filtering, prediction, timeout re-acquisition, and reset()

}  // namespace
