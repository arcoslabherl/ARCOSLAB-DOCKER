/// @file exception.h
/// Fake libfranka (test double): libfranka's exception types, with the same
/// names and hierarchy (all derive from franka::Exception, a
/// std::runtime_error), so the driver's catch clauses work unchanged. When
/// each one is thrown is documented on Robot and Gripper; the summary below
/// is for the fake only.
#pragma once

#include <stdexcept>
#include <string>

namespace franka {

/// Base of every libfranka exception. The driver catches this one around
/// control() and treats it as an emergency.
struct Exception : public std::runtime_error {
  using std::runtime_error::runtime_error;
};
/// A command the robot rejects: control() after a reflex without
/// automaticErrorRecovery(); gripper arguments out of range.
struct CommandException : public Exception {
  using Exception::Exception;
};
/// No robot on the network: Robot's constructor with FAKE_FRANKA_UNREACHABLE=1.
struct NetworkException : public Exception {
  using Exception::Exception;
};
/// control() aborted by a reflex: injected through the reflex file, a
/// non-finite command, or a limit violation with FAKE_FRANKA_STRICT=1.
struct ControlException : public Exception {
  using Exception::Exception;
};
/// Real-time scheduling could not be set up. Never thrown by the fake.
struct RealtimeException : public Exception {
  using Exception::Exception;
};
/// readOnce() while control() runs.
struct InvalidOperationException : public Exception {
  using Exception::Exception;
};

}  // namespace franka
