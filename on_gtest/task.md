# GoogleTest: SSL Vision Ball Tracker

Write a comprehensive **GoogleTest** unit test suite for a RoboCup SSL geometry and ball-tracking module (`ssl::BallTracker` and angle/field helpers). Your tests will be graded against both a suite of hidden buggy implementations (mutants): a good test suite passes the reference code and catches every mutant.

## Implement

Edit **`tests/student_tests.cpp` only**. Test against the interface and contracts in `include/ball_tracker.hpp`.

### Build and run locally

```sh
cmake -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

You can also run the test binary directly (useful for filtering or listing tests):

```sh
./build/student_tests --gtest_list_tests
./build/student_tests --gtest_filter="BallTrackerTest.*"
```

## Required test coverage

| Area | What your tests must verify |
| --- | --- |
| **Angle math** | `normalizeAngle()` wraps into `(-pi, pi]` (including `-pi -> +pi` and multi-turn angles) and throws `std::invalid_argument` on `NaN`/`Inf`. `shortestAngularDiff()` returns the signed shortest delta from `from_rad` to `to_rad` across the `+-pi` seam. |
| **Field helpers** | `isInsideField()` treats boundaries inclusively (`<=`), respects positive/negative `margin_m`, and validates inputs. `clampToField()` clamps `x` to `+-half_length_m` and `y` to `+-half_width_m` independently. |
| **Config & input validation** | `BallTracker` constructor rejects invalid config values (`smoothing_alpha` at `0` or `> 1`, non-positive limits, bad confidence/field). `update()` and `estimateAt()` throw `std::invalid_argument` on `NaN`/`Inf` or out-of-range confidence without mutating tracker state. |
| **Filtering & timestamps** | Low-confidence (`< min_confidence`) and out-of-bounds detections return `LowConfidence` / `OutOfBounds` without updating position, velocity, or `last_timestamp`. Duplicate (`dt == 0`) and backwards timestamps return `StaleTimestamp`. |
| **Smoothing, outliers & prediction** | EMA position/velocity update matches the spec (`smoothing_alpha`). Jumps `> max_jump_distance_m` return `OutlierRejected`, increment `consecutiveRejects()`, and leave position, velocity, and `last_timestamp` intact. `estimateAt()` extrapolates `position + velocity * dt` and returns `std::nullopt` before `last_timestamp` or past `stale_timeout_s`. |
| **Timeout re-acquisition & reset** | After `stale_timeout_s` elapses, the next valid detection re-acquires at the new position with zero velocity (even beyond `max_jump_distance_m`). `reset()` clears estimate, timestamp, and `consecutiveRejects()`. |

## GTest features required

- Use **`TEST`** for stateless helper checks, **`TEST_F`** (with `SetUp()`) for stateful `BallTracker` scenarios, and at least one **`TEST_P`** + **`INSTANTIATE_TEST_SUITE_P`** parameterized suite (e.g., angle wrap-around or field boundary cases).
- Use **`EXPECT_NEAR`** (not `EXPECT_EQ`) for floating-point values and **`EXPECT_THROW(..., std::invalid_argument)`** for invalid inputs.
- Use **`ASSERT_TRUE(est.has_value())`** before dereferencing `std::optional<BallState>`, and **`SCOPED_TRACE`** when verifying multi-step sequences.
- Compile cleanly with zero warnings under `-Wall -Wextra -Werror -pedantic`.

## Please note:

- Write **independent** tests: your suite must pass when run with `--gtest_shuffle`.
- Do not modify `include/ball_tracker.hpp`, `src/ball_tracker.cpp`, or `CMakeLists.txt`.
- Only `tests/student_tests.cpp` is compiled and graded by the auto-checker.

## Quick knowledge check:

1. When should you prefer `ASSERT_TRUE` over `EXPECT_TRUE` in a GoogleTest body?
2. Why does `EXPECT_NEAR` exist instead of relying on `EXPECT_DOUBLE_EQ` for rotated/wrapped angles?
3. What is the difference between `TEST_F` and `TEST_P`, and when does `SetUp()` run relative to each test case?

## Submit

Update `tests/student_tests.cpp` and open a PR.
