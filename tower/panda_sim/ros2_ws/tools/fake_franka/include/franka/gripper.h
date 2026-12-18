/// @file gripper.h
/// Fake libfranka (test double): the Franka Hand, with the names and
/// signatures of libfranka 0.8.0's Gripper that the Panda driver uses. The
/// fingers move in a loop that sleeps, so every command blocks as the real
/// one does; an object between the fingers stops them (FAKE_GRIPPER_*, see
/// tools/fake_franka/README.md).
#pragma once

#include <string>

#include <franka/robot.h>

namespace franka {

/// What readOnce() returns.
struct GripperState {
  /// Distance between the fingers, m.
  double width{0.0};
  /// Widest opening, m (0.08 here, as the Franka Hand's).
  double max_width{0.0};
  /// True after a grasp() that ended inside its epsilon band; cleared by
  /// move(), stop() and homing().
  bool is_grasped{false};
  /// Degrees Celsius. Always 30 here.
  uint16_t temperature{0};
  /// Time since the Gripper was constructed, ms.
  Duration time{};
};

/// The fake hand. Every command runs on the calling thread and returns when
/// the fingers stop. readOnce() is safe from another thread.
class Gripper {
 public:
  /// `franka_address` is only printed. The width starts at FAKE_GRIPPER_WIDTH0
  /// (0.04 m): the real hand doesn't know its width before homing() either.
  explicit Gripper(const std::string& franka_address);
  ~Gripper();

  /// Sleeps FAKE_GRIPPER_HOMING_TIME (2 s), then reports the fingers fully
  /// open (0.08 m) with no grasp. Always true. The real hand closes and opens
  /// fully to measure its range.
  bool homing() const;
  /// Moves the fingers to `width` (m) at `speed` (m/s, clipped to
  /// FAKE_GRIPPER_MAX_SPEED). Returns false when the object stops the
  /// fingers before `width`. Throws CommandException when `width` is outside
  /// [0, 0.08] m or `speed` <= 0.
  bool move(double width, double speed) const;
  /// Closes to `width` (m) at `speed` (m/s); `force` (N) is only printed.
  /// Returns true, and sets is_grasped, when the fingers stop between
  /// width - epsilon_inner and width + epsilon_outer (m): with an object,
  /// where it stops them. Throws CommandException when `width` is outside
  /// [0, 0.08] m, `speed` <= 0 or `force` <= 0.
  bool grasp(double width, double speed, double force,
             double epsilon_inner = 0.005, double epsilon_outer = 0.005) const;
  /// Clears is_grasped and returns true. Unlike the real hand, it does not
  /// interrupt a move() or grasp() running on another thread.
  bool stop() const;
  /// The current state.
  GripperState readOnce() const;

  struct Impl;

 private:
  Impl* impl_;  // leaked on purpose, see Robot
};

}  // namespace franka
