"""Active neck node: the camera mount's servos follow /television/head_pose.

Dry run by default (live: false): reads the servos and prints the goals
it would send, writes nothing. Live: torque on, goals at rate_hz, within
range_deg of neutral and the mount's safe ends, at max_speed_deg_s.

Stops (torque off, node exits) when: no head pose for head_timeout_s, a
servo is more than max_error_deg from its goal, a hardware error, or the
bus fails. At start it refuses unless the camera is at neutral (by hand).
"""

import math
import os
import signal
import threading
import time

import rclpy
from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

from television_teleop.neck import Axis, Follower, Settle, deg, head_yaw_pitch, wrap_deg

# X series control table (XL330)
ADDR_OPERATING_MODE = 11
ADDR_TORQUE_ENABLE = 64
ADDR_HARDWARE_ERROR = 70
ADDR_POSITION_I = 82
ADDR_POSITION_P = 84
ADDR_PROFILE_ACC = 108
ADDR_PROFILE_VEL = 112
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132
MODE_POSITION = 3
PROFILE_VEL_UNIT_DEG_S = 0.229 * 360.0 / 60.0     # 0.229 rev/min
SERVO_LAG_S = 0.3  # s: how far behind a moving goal a servo may trail
PROFILE_ACC_UNIT_DEG_S2 = 214.577 * 360.0 / 3600.0  # 214.577 rev/min^2
# The GELLO's U2D2: its servos have IDs 1 and 2 too
GELLO_SERIAL = 'FTBEO7H2'


class Stop(Exception):
    """A reason to turn the torque off and exit."""


def signed32(value):
    return value - (1 << 32) if value >= (1 << 31) else value


class Bus:

    def __init__(self, path, baud):
        self.port = PortHandler(path)
        self.packet = PacketHandler(2.0)
        if not self.port.openPort():
            raise Stop(f'cannot open {path}')
        if not self.port.setBaudRate(baud):
            raise Stop(f'cannot set {baud} baud')

    def _check(self, what, result, error):
        if result != COMM_SUCCESS:
            raise Stop(f'{what}: {self.packet.getTxRxResult(result)}')
        if error:
            raise Stop(f'{what}: {self.packet.getRxPacketError(error)}')

    def read(self, servo_id, addr, size):
        reader = {1: self.packet.read1ByteTxRx, 2: self.packet.read2ByteTxRx,
                  4: self.packet.read4ByteTxRx}[size]
        value, result, error = reader(self.port, servo_id, addr)
        self._check(f'read {addr} from ID {servo_id}', result, error)
        return value

    def write(self, servo_id, addr, size, value):
        writer = {1: self.packet.write1ByteTxRx, 2: self.packet.write2ByteTxRx,
                  4: self.packet.write4ByteTxRx}[size]
        result, error = writer(self.port, servo_id, addr, value)
        self._check(f'write {addr} to ID {servo_id}', result, error)

    def position(self, servo_id):
        return signed32(self.read(servo_id, ADDR_PRESENT_POSITION, 4))

    def recover(self):
        """After a transaction cut short (Ctrl+C mid-packet): the SDK keeps
        the port marked busy and refuses every packet after it. Free it and
        drop the half-received bytes."""
        time.sleep(0.03)
        self.port.is_using = False
        try:
            self.port.ser.reset_input_buffer()
        except Exception:
            pass

    def close(self):
        self.port.closePort()


class NeckNode(Node):

    def __init__(self):
        super().__init__('television_neck')
        p = self.declare_parameter
        self.port_path = p('port', '').value
        self.baud = int(p('baud', 57600).value)
        self.live = bool(p('live', False).value)
        range_deg = float(p('range_deg', 3.0).value)
        self.max_speed = float(p('max_speed_deg_s', 4.0).value)
        if not 0.0 < self.max_speed <= 60.0:
            raise Stop(f'max_speed_deg_s {self.max_speed:g}: must be in (0, 60]')
        # Position gains for this run (RAM, lost at power off); -1: leave the servo's
        self.p_gain = int(p('position_p_gain', -1).value)
        self.i_gain = int(p('position_i_gain', -1).value)
        for name, gain in (('P', self.p_gain), ('I', self.i_gain)):
            if gain > 2000:
                raise Stop(f'position {name} gain {gain}: at most 2000 here')
        self.rate_hz = float(p('rate_hz', 20.0).value)
        if not 1.0 <= self.rate_hz <= 50.0:
            raise Stop(f'rate_hz {self.rate_hz:g}: must be in [1, 50]')
        self.start_tolerance = float(p('start_tolerance_deg', 5.0).value)
        self.head_timeout = float(p('head_timeout_s', 2.0).value)
        # A servo trails a moving goal by about SERVO_LAG_S of travel (measured
        # 4-5 deg at 20 deg/s, P 800), so the stuck check allows for it
        self.max_error = float(p('max_error_deg', 5.0).value) + SERVO_LAG_S * self.max_speed
        self.axes = {}
        for name in ('yaw', 'pitch'):
            self.axes[name] = Axis(
                name, int(p(f'{name}_id', 0).value),
                float(p(f'{name}_neutral_deg', 0.0).value),
                float(p(f'{name}_min_deg', 0.0).value),
                float(p(f'{name}_max_deg', 0.0).value),
                int(p(f'{name}_sign', 1).value), range_deg)
        # Absolute pitch (from gravity) unless pitch_level_deg is negative
        level = float(p('pitch_level_deg', -1.0).value)
        self.pitch_level = level if level >= 0.0 else None
        self.follower = Follower(self.axes['yaw'], self.axes['pitch'], self.max_speed, self.rate_hz,
                                 self.pitch_level)

        self.check_port()
        self.log_usb_latency()
        self.bus = Bus(self.port_path, self.baud)
        self.torque = False
        try:
            self.present = self.check_start()
            self.follower.start(self.present)
            if self.live:
                self.prepare_live()
        except BaseException:
            self.torque_off()
            self.bus.close()
            raise
        for a in self.axes.values():
            self.get_logger().info(
                f'{a.name} (ID {a.id}): {deg(a.low):.1f}..{deg(a.high):.1f} deg, '
                f'neutral {deg(a.neutral):.1f}, now {deg(self.present[a.name]):.1f}')
        self.get_logger().info(
            ('LIVE: torque on, the servos follow the head' if self.live else
             'DRY RUN: nothing is written to the servos') +
            f' (range {range_deg:g} deg, {self.max_speed:g} deg/s). '
            'Yaw reference: the head after 1 s still, looking forward. Pitch: ' +
            (f'absolute, head horizontal = camera at {self.pitch_level:g} deg.'
             if self.pitch_level is not None else 'relative to the reference.') +
            f' Stops if a servo is more than {self.max_error:.0f} deg from its goal for 0.5 s.')

        self.head = None          # (yaw, pitch, monotonic time)
        self.settle = Settle()
        self.over_error_since = {}
        self.last_log = 0.0
        self.last_error_check = 0.0
        self.tick_times = []      # how long each control tick takes (bus time)
        self.last_timing = time.monotonic()
        self.stopped = None
        self.create_subscription(PoseStamped, 'television/head_pose', self.on_head, 10)
        self.create_timer(1.0 / self.rate_hz, self.tick)

    # Start

    def check_port(self):
        if not os.path.exists(self.port_path):
            raise Stop(f'{self.port_path} not found (U2D2 plugged in? NECK_PORT=...)')
        real = os.path.realpath(self.port_path)
        folder = os.path.dirname(self.port_path) if '/serial/by-id/' in self.port_path \
            else '/hostdev/serial/by-id'
        if GELLO_SERIAL in self.port_path or any(
                GELLO_SERIAL in n and os.path.realpath(os.path.join(folder, n)) == real
                for n in (os.listdir(folder) if os.path.isdir(folder) else [])):
            raise Stop(f"{self.port_path} is the GELLO's U2D2, not the camera mount's")

    def log_usb_latency(self):
        """The FTDI adapter holds each answer up to its latency timer (16 ms
        by default): with 4 packets per tick, that limits the rate."""
        tty = os.path.basename(os.path.realpath(self.port_path))
        try:
            with open(f'/sys/bus/usb-serial/devices/{tty}/latency_timer') as f:
                ms = int(f.read())
        except (OSError, ValueError):
            return
        self.get_logger().info(f'U2D2 ({tty}) latency timer: {ms} ms' +
                               ('' if ms <= 2 else " ('make usb-latency' sets 1 ms)"))

    def check_start(self):
        """Present positions; refuses unless in position mode and at neutral."""
        present = {}
        for a in self.axes.values():
            mode = self.bus.read(a.id, ADDR_OPERATING_MODE, 1)
            if mode != MODE_POSITION:
                raise Stop(f'{a.name} (ID {a.id}) is in operating mode {mode}, not position (3)')
            if self.bus.read(a.id, ADDR_TORQUE_ENABLE, 1):
                raise Stop(f'{a.name} (ID {a.id}) has its torque on: another program is '
                           'driving it? Restart the mount\'s power if not.')
            error = self.bus.read(a.id, ADDR_HARDWARE_ERROR, 1)
            if error:
                raise Stop(f'{a.name} (ID {a.id}) hardware error 0x{error:02x}: power-cycle it')
            pos = self.bus.position(a.id)
            off = deg(pos - a.neutral)
            if abs(off) > self.start_tolerance:
                raise Stop(f'{a.name} (ID {a.id}) at {deg(pos):.1f} deg, {off:+.1f} from neutral '
                           f'{deg(a.neutral):.1f} (more than {self.start_tolerance:g}). '
                           'Move the camera to neutral by hand (make neck-read shows it).')
            present[a.name] = pos
        return present

    def prepare_live(self):
        """Servo-side speed limit (twice ours, a backstop), hold, torque on."""
        vel = max(1, round(2.0 * self.max_speed / PROFILE_VEL_UNIT_DEG_S))
        acc = max(1, round(2.0 * self.max_speed * 10.0 / PROFILE_ACC_UNIT_DEG_S2))
        for a in self.axes.values():
            self.bus.write(a.id, ADDR_PROFILE_ACC, 4, acc)
            self.bus.write(a.id, ADDR_PROFILE_VEL, 4, vel)
            if self.p_gain >= 0:
                self.bus.write(a.id, ADDR_POSITION_P, 2, self.p_gain)
            if self.i_gain >= 0:
                self.bus.write(a.id, ADDR_POSITION_I, 2, self.i_gain)
            self.get_logger().info(
                f'{a.name} (ID {a.id}): position gains P {self.bus.read(a.id, ADDR_POSITION_P, 2)}, '
                f'I {self.bus.read(a.id, ADDR_POSITION_I, 2)}')
            # Goal = where it is, so torque on does not move it
            self.bus.write(a.id, ADDR_GOAL_POSITION, 4, self.present[a.name] & 0xFFFFFFFF)
        self.torque = True
        for a in self.axes.values():
            self.bus.write(a.id, ADDR_TORQUE_ENABLE, 1, 1)

    # Loop

    def on_head(self, msg):
        q = msg.pose.orientation
        yaw, pitch = head_yaw_pitch(q.x, q.y, q.z, q.w)
        if not (math.isfinite(yaw) and math.isfinite(pitch)):
            return
        now = time.monotonic()
        self.head = (yaw, pitch, now)
        if self.follower.reference is None:
            self.settle.add(now, yaw, pitch)

    def tick(self):
        if self.stopped:
            return
        start = time.monotonic()
        try:
            self.step()
        except Stop as e:
            self.stop(str(e))
        self.tick_times.append(time.monotonic() - start)
        if start - self.last_timing >= 5.0 and self.follower.reference is not None:
            t = sorted(self.tick_times)
            period = 1000.0 / self.rate_hz
            self.say(f'Bus time per tick: median {1000 * t[len(t) // 2]:.0f} ms, '
                     f'max {1000 * t[-1]:.0f} ms (of {period:.0f} ms at {self.rate_hz:g} Hz)')
            self.tick_times, self.last_timing = [], start

    def step(self):
        now = time.monotonic()
        if self.head is None:
            if now - self.last_log > 5.0:
                self.get_logger().info('Waiting for /television/head_pose (make stream, headset in VR)...')
                self.last_log = now
            return
        yaw, pitch, stamp = self.head
        if self.follower.reference is None:
            # Not yet: the servos hold where they are
            if now - stamp > 0.2 or not self.settle.still():
                if now - self.last_log > 1.0:
                    self.get_logger().info('Head pose arriving: hold your head still, looking forward...')
                    self.last_log = now
                return
            self.follower.set_reference(yaw, pitch)
            self.get_logger().info('Reference set: following the head.')
        if now - stamp > self.head_timeout:
            raise Stop(f'no head pose for {self.head_timeout:g} s')

        goal = self.follower.update(yaw, pitch)
        for a in self.axes.values():
            if self.live:
                self.bus.write(a.id, ADDR_GOAL_POSITION, 4, goal[a.name])
            self.present[a.name] = self.bus.position(a.id)
            err = abs(deg(self.present[a.name] - goal[a.name]))
            # Dry run: nothing is sent, so the servos never reach the goals
            if self.live and err > self.max_error:
                since = self.over_error_since.setdefault(a.name, now)
                if now - since > 0.5:
                    raise Stop(f'{a.name} is {err:.1f} deg from its goal (stuck or pushed?)')
            else:
                self.over_error_since.pop(a.name, None)

        if now - self.last_error_check > 0.5:
            self.last_error_check = now
            for a in self.axes.values():
                error = self.bus.read(a.id, ADDR_HARDWARE_ERROR, 1)
                if error:
                    raise Stop(f'{a.name} hardware error 0x{error:02x}')

        if now - self.last_log > 0.5:
            self.last_log = now
            ref = self.follower.reference
            head_pitch = pitch if self.pitch_level is not None else pitch - ref[1]
            print(f'head yaw {wrap_deg(yaw - ref[0]):+6.1f} pitch {head_pitch:+6.1f} deg | ' +
                  '  '.join(f'{a.name} goal {deg(goal[a.name] - a.neutral):+5.1f} '
                            f'now {deg(self.present[a.name] - a.neutral):+5.1f}'
                            for a in self.axes.values()) +
                  ' deg from neutral' + ('' if self.live else '  (dry run)'), flush=True)

    # Stop

    def stop(self, reason):
        self.stopped = reason
        self.say(f'STOP: {reason}.', error=True)
        self.torque_off()
        raise SystemExit(1)

    def say(self, text, error=False):
        """Log, or print once ROS is shut down (Ctrl+C)."""
        try:
            (self.get_logger().error if error else self.get_logger().info)(text)
        except Exception:
            print(text, flush=True)

    def torque_off(self):
        """Torque off on both servos, checked by reading it back. A second
        Ctrl+C does not cut it short."""
        if not self.torque:
            return
        main_thread = threading.current_thread() is threading.main_thread()
        previous = signal.signal(signal.SIGINT, signal.SIG_IGN) if main_thread else None
        try:
            self.bus.recover()
            failed = []
            for a in self.axes.values():
                for _ in range(5):
                    try:
                        self.bus.write(a.id, ADDR_TORQUE_ENABLE, 1, 0)
                        if self.bus.read(a.id, ADDR_TORQUE_ENABLE, 1) == 0:
                            break
                    except Stop:
                        pass
                    self.bus.recover()
                else:
                    failed.append(a.name)
            for name in failed:
                self.say(f'Could not turn {name} torque off: unplug the mount\'s power', error=True)
            if not failed:
                self.say('Torque off (both servos, checked).')
            self.torque = False
        finally:
            if main_thread and previous is not None:
                signal.signal(signal.SIGINT, previous)

    def destroy_node(self):
        self.torque_off()
        self.bus.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    code = 0
    try:
        node = NeckNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Stop as e:
        print(f'ERROR: {e}', flush=True)
        code = 1
    except SystemExit as e:
        code = e.code or 0
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(code)
