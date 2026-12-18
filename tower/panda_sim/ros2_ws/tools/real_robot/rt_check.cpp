/// @file rt_check.cpp
/// Runs the two real-time checks libfranka makes before it controls the robot
/// when the Robot is created with the default RealtimeConfig::kEnforce (as the
/// Panda driver does): raising this thread to the highest SCHED_FIFO priority
/// (needs the container's rtprio limit, 'make run REAL=1') and a real-time
/// kernel (/sys/kernel/realtime: PREEMPT_RT booted). No robot needed, only
/// libfranka. Exit 0 when both pass, 1 otherwise; 'make rt-check' is judged by
/// the last line.
#include <franka/control_tools.h>

#include <iostream>
#include <string>

int main() {
  std::string error;
  const bool priority = franka::setCurrentThreadToHighestSchedulerPriority(&error);
  const bool kernel = franka::hasRealtimeKernel();

  std::cout << "Highest SCHED_FIFO priority: "
            << (priority ? "OK" : "FAILED (" + error + ")") << "\n"
            << "Real-time kernel (/sys/kernel/realtime): "
            << (kernel ? "OK" : "NO") << "\n";

  if (priority && kernel) {
    std::cout << "libfranka's real-time checks pass.\n";
    return 0;
  }
  std::cout << "libfranka would refuse to control the robot.\n";
  return 1;
}
