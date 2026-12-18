/// @file robot.h
/// Fake libfranka (test double): the part of libfranka 0.8.0's Robot API that
/// the Panda driver (panda_driver_topics) and real_robot/nudge.cpp use, with
/// the same names and signatures, so both build against it unchanged. There
/// is no robot behind it: control() runs the caller's motion generator at
/// 1 kHz on the calling thread and checks every command against the Panda's
/// limits (src/robot.cpp). Settings come from FAKE_FRANKA_* environment
/// variables, see tools/fake_franka/README.md.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <memory>
#include <stdexcept>
#include <string>

namespace franka {

/// A time span in whole milliseconds, as libfranka passes it to the motion
/// generator: 0 on the first call, 1 ms per cycle, more when packets were
/// lost in between.
class Duration {
 public:
  Duration() noexcept = default;
  explicit Duration(uint64_t milliseconds) noexcept : ms_(milliseconds) {}
  /// The span in seconds.
  double toSec() const noexcept { return static_cast<double>(ms_) / 1000.0; }
  /// The span in milliseconds.
  uint64_t toMSec() const noexcept { return ms_; }

 private:
  uint64_t ms_{0};
};

/// The robot state handed to the motion generator every cycle and returned
/// by readOnce(). Only these fields of libfranka's RobotState exist. The fake
/// fills q, q_d, dq, dq_d, ddq_d and time; the torques stay zero.
struct RobotState {
  /// Measured joint positions, rad: q_d followed with a first-order lag
  /// (FAKE_FRANKA_TAU), not the arm's dynamics.
  std::array<double, 7> q{};
  /// Last commanded joint positions the robot accepted, rad (after the rate
  /// limiter, and extrapolated while packets are lost).
  std::array<double, 7> q_d{};
  /// Measured joint velocities, rad/s. The fake copies dq_d here.
  std::array<double, 7> dq{};
  /// Commanded joint velocities, rad/s: finite difference of q_d over 1 ms.
  std::array<double, 7> dq_d{};
  /// Commanded joint accelerations, rad/s^2: finite difference of dq_d.
  std::array<double, 7> ddq_d{};
  /// Measured joint torques, N m. Always zero: no dynamics.
  std::array<double, 7> tau_J{};
  /// Estimated external torques, N m. Always zero: no contact.
  std::array<double, 7> tau_ext_hat_filtered{};
  /// Share of the last control packets that reached the robot, 0 to 1.
  /// Always 1.0 here: the fake never updates it, not even when
  /// FAKE_FRANKA_LOSE_EVERY drops packets (those show up as a longer
  /// Duration in the callback and as "missed" in the summary). Tools that
  /// read it, such as nudge.cpp, see 1.0 on the fake.
  double control_command_success_rate{1.0};
  /// Time since control() started, whole ms, lost packets included.
  Duration time{};
};

/// Internal controller the robot runs for the motion. Ignored by the fake.
enum class ControllerMode { kJointImpedance, kCartesianImpedance };
/// Whether libfranka insists on a real-time kernel. Ignored by the fake.
enum class RealtimeConfig { kEnforce, kIgnore };

/// Base of every command: with motion_finished set, control() sends the
/// command and returns (see MotionFinished()).
struct Finishable {
  bool motion_finished = false;
};

/// Joint position command, rad, J1..J7. Implicit from an array, as in
/// libfranka; the initializer-list form throws std::invalid_argument when it
/// doesn't hold exactly 7 values.
struct JointPositions : public Finishable {
  JointPositions(const std::array<double, 7>& joint_positions) noexcept  // NOLINT: implicit, like libfranka
      : q(joint_positions) {}
  JointPositions(std::initializer_list<double> joint_positions) {
    if (joint_positions.size() != q.size()) {
      throw std::invalid_argument("Invalid number of elements in joint_positions.");
    }
    std::size_t i = 0;
    for (double value : joint_positions) {
      q[i++] = value;
    }
  }
  std::array<double, 7> q{};
};

/// Marks a command as the last one of the motion: control() returns after it.
template <class T>
inline T MotionFinished(T command) noexcept {
  command.motion_finished = true;
  return command;
}

/// The fake robot. Constructing it "connects"; nothing moves until control()
/// is called. readOnce() may be called from another thread while control()
/// runs (it throws, as libfranka does), and the summary and reflex trigger
/// files are polled from inside control() itself.
class Robot {
 public:
  /// The caller's motion generator: gets the state and the time since the
  /// previous call (0 ms on the first call, 1 ms normally, more after lost
  /// packets) and returns the next joint positions.
  using JointPositionsCallback =
      std::function<JointPositions(const RobotState&, franka::Duration)>;

  /// Reads the FAKE_FRANKA_* settings and starts at FAKE_FRANKA_Q0.
  /// `franka_address` is only printed; `realtime_config` and `log_size` are
  /// ignored (no real-time scheduling, no log of the last states). Throws
  /// NetworkException when FAKE_FRANKA_UNREACHABLE=1, as libfranka does
  /// without a robot on the network.
  explicit Robot(const std::string& franka_address,
                 RealtimeConfig realtime_config = RealtimeConfig::kEnforce,
                 size_t log_size = 50);
  ~Robot();

  /// Runs `motion_generator_callback` every 1 ms until it returns a command
  /// with motion_finished set, or until a reflex. Blocks the calling thread
  /// for the whole motion: the driver calls it from its own libfranka_thread.
  /// `limit_rate` runs libfranka 0.8.0's rate limiter on every command, as
  /// on the robot (FAKE_FRANKA_LIMIT_RATE overrides it); `controller_mode` is
  /// ignored and `cutoff_frequency` only printed: the low-pass filter is not
  /// modelled. Throws CommandException if a reflex happened before and
  /// automaticErrorRecovery() wasn't called; ControlException on a reflex
  /// (injected through the reflex file, a non-finite command, or any limit
  /// violation when FAKE_FRANKA_STRICT=1). Prints a summary of the motion to
  /// stderr when it ends either way.
  void control(JointPositionsCallback motion_generator_callback,
               ControllerMode controller_mode = ControllerMode::kJointImpedance,
               bool limit_rate = true,
               double cutoff_frequency = 100.0);

  /// The current q and q_d (the other fields stay zero). Throws
  /// InvalidOperationException while control() runs, as libfranka does.
  RobotState readOnce();
  /// Clears the reflex so that control() can be called again. On the real
  /// robot it also resets the errors and releases the brakes.
  void automaticErrorRecovery();

  /// Collision thresholds (torques in N m, forces in N). Both overloads only
  /// print: the fake has no contact model.
  void setCollisionBehavior(const std::array<double, 7>& lower_torque_thresholds,
                            const std::array<double, 7>& upper_torque_thresholds,
                            const std::array<double, 6>& lower_force_thresholds,
                            const std::array<double, 6>& upper_force_thresholds);
  void setCollisionBehavior(
      const std::array<double, 7>& lower_torque_thresholds_acceleration,
      const std::array<double, 7>& upper_torque_thresholds_acceleration,
      const std::array<double, 7>& lower_torque_thresholds_nominal,
      const std::array<double, 7>& upper_torque_thresholds_nominal,
      const std::array<double, 6>& lower_force_thresholds_acceleration,
      const std::array<double, 6>& upper_force_thresholds_acceleration,
      const std::array<double, 6>& lower_force_thresholds_nominal,
      const std::array<double, 6>& upper_force_thresholds_nominal);
  /// Joint stiffness, N m/rad per joint. Only printed (no dynamics).
  void setJointImpedance(const std::array<double, 7>& K_theta);
  /// Cartesian stiffness (N/m, N m/rad). Only printed.
  void setCartesianImpedance(const std::array<double, 6>& K_x);

  struct Impl;

 private:
  Impl* impl_;  // deliberately leaked: the driver exit()s from a signal
                // handler while its control thread may still use it
};

}  // namespace franka
