'''
SITL tests for the hybrid control logic of the thesis vehicle.

Tested, unmodified:  scripts/main.lua  (hybrid control logic, upper layer)
                     scripts/arm-disarm.lua  (RC6 arm/disarm toggle)
Test IDs follow the thesis tables 6.1 - 6.6.

How the parts of the real vehicle are replaced:
  * Pi (lower layer)   FakePi below: speaks the real PI_STATUS / ARDU_STATUS
                       frames on SITL's simulated CAN bus (UDP multicast).
                       It also contains a model of the Pi's brake (table 5.8).
  * RC transmitter     autotest RC input (SITL RC UDP port), RC loss = SIM_RC_FAIL=1
  * GNSS               SITL NMEA GNSS with heading (HDT) instead of the UM982
  * ELRS telemetry     the real elrs_custom_telem module, wrapped by a spy that
                       mirrors the values main.lua hands it as NAMED_VALUE_FLOAT

Vehicle parameters come from HYBRID_PARAMS (default ~/p.param, thesis table 5.10).

Results are appended as JSON lines to HYBRID_RESULTS (default
./hybrid_results.jsonl); render them with rover_hybrid_report.py.

Run it from an EMPTY working directory - autotest installs (and deletes) the
scripts in ./scripts:
  mkdir -p build/hybrid_run && cd build/hybrid_run
  python3 ../../Tools/autotest/autotest.py test.RoverHybrid
'''

import contextlib
import json
import math
import os
import re
import shutil
import socket
import struct
import threading
import time

from pymavlink import mavutil

import rover
from vehicle_test_suite import NotAchievedException

REPO = os.path.realpath(os.path.join(os.path.dirname(__file__), '..', '..'))
# the vehicle's Lua scripts (main.lua, arm-disarm.lua, elrs_custom_telem.lua)
SCRIPTS_SRC = os.path.abspath(os.environ.get('HYBRID_SCRIPTS', os.path.join(REPO, 'scripts')))
# the telemetry module sits in scripts/modules/ on the vehicle; a flat copy is accepted too
ELRS_MODULE_SRC = next((p for p in (os.path.join(SCRIPTS_SRC, 'modules', 'elrs_custom_telem.lua'),
                                    os.path.join(SCRIPTS_SRC, 'elrs_custom_telem.lua')) if os.path.exists(p)),
                       os.path.join(SCRIPTS_SRC, 'modules', 'elrs_custom_telem.lua'))
VEHICLE_PARAMS = os.environ.get('HYBRID_PARAMS', os.path.expanduser('~/p.param'))
RESULTS_FILE = os.environ.get('HYBRID_RESULTS', 'hybrid_results.jsonl')

# Rover mode numbers
MANUAL, HOLD, AUTO, SMART_RTL = 0, 4, 10, 12
MODE_NAMES = {0: 'MANUAL', 4: 'HOLD', 10: 'AUTO', 11: 'RTL', 12: 'SMART_RTL', 16: 'INITIALISING'}

# MODE_CH = 8 switch positions.  Rover only acts on a *change* of switch
# position, so each mode lists every position that selects it
# (MODE1/4/6 = Hold, MODE2/3 = Manual, MODE5 = SmartRTL).
MODE_PWM = {HOLD: 1165, MANUAL: 1425, SMART_RTL: 1685}
MODE_PWM_ALT = {HOLD: [1165, 1555, 1850], MANUAL: [1425, 1295], SMART_RTL: [1685]}

RC_STEER, RC_THROTTLE, RC_ARM, RC_REVERSE, RC_MODE, RC_HANDBRAKE = 1, 3, 6, 7, 8, 9
# RC7 (reverse switch) rests high: RC7_TRIM 2011 -> SERVO3 passthrough -> +1 on DroneCAN = forward.
# Pulled low (RC7_MIN 987) it gives -1 = reverse (thesis 5.3: 1 inactive, -1 active).
REVERSE_ON_PWM, REVERSE_OFF_PWM = 1000, 2000
BASE_RC = {1: 1500, 2: 1500, 3: 1500, 4: 1500, 5: 1000, 6: 1000, 7: REVERSE_OFF_PWM, 8: MODE_PWM[HOLD], 9: 1000}

TICK = 0.3                  # main.lua UPDATE_MS
PI_BRAKE_DELAY = float(os.environ.get('HYBRID_PI_BRAKE_DELAY', 1.0))   # thesis 6.2: brake reaction ~1 s
PI_TIMEOUT = 3.0            # table 5.8: no ARDU_STATUS for 3 s -> brake
PI_PERIOD = float(os.environ.get('HYBRID_PI_PERIOD', 0.05))   # PI_STATUS period (assumed 20 Hz)
# optional: run a copy of main.lua with a different BRAKE_ECHO_MS (the original file is not changed)
ECHO_MS = os.environ.get('HYBRID_ECHO_MS')
# RC loss is detected after RC_FS_TIMEOUT (ArduRover 4.7+). Rover 4.6 has no such
# parameter and uses a fixed 0.5 s; see AutoTestRoverHybrid.rc_fs_timeout().
RC_LOSS_DETECT_46 = 0.5
# optional: run another ArduRover SITL binary, e.g. one built from the Rover-4.6.3 tag
HYBRID_BINARY = os.environ.get('HYBRID_BINARY')

# Parameters that cannot be simulated as on the vehicle.  Everything else is
# taken from the vehicle parameter file unchanged.
SIM_ADAPTATIONS = {
    # UM982 (GPS1_TYPE 25, moving baseline) is not simulated; SITL's NMEA GNSS
    # with HDT heading feeds the same EKF3 GPS-yaw path (EK3_SRC1_YAW = 2).
    'GPS1_TYPE': 5,
    'SIM_GPS1_TYPE': 5,
    'SIM_GPS1_HDG': 1,
    'GPS_AUTO_CONFIG': 0,
    # the SITL rover model reads steering from output 1 and throttle from
    # output 3; on the vehicle all three go over DroneCAN to the Pi.
    'SERVO1_FUNCTION': 26,
    'SERVO3_FUNCTION': 70,
    'SERVO5_FUNCTION': 57,
    # simulated CAN bus = UDP multicast
    'SIM_CAN_TYPE1': 1,
    # the reverse passthrough moved from SERVO3 to SERVO5 (above), so SERVO5 is put on
    # DroneCAN too: vehicle bitmask 7 (servos 1-3) + servo 5
    'CAN_D1_UC_SRV_BM': 23,
    # SITL invents ESC telemetry for motor outputs; on the vehicle the only
    # ESC telemetry is the Pi's uavcan.equipment.esc.Status
    'SIM_ESC_TELEM': 0,
}

SPY_MODULE = '''
-- TEST DOUBLE (SITL only).  Wraps the real elrs_custom_telem module and mirrors
-- the values main.lua hands to it as NAMED_VALUE_FLOAT messages, so the test
-- can read what would be sent to the transmitter (HBRK, LCTRL, GPSOK, ARMED).
local real = require("elrs_custom_telem_real")
local spy = setmetatable({}, {__index = real})
spy.__index = spy

function spy.new()
    return setmetatable(real.new(), spy)
end

function spy:update()
    local ret = real.update(self)
    gcs:send_named_float("HBRK", self._handbrake or -1)
    gcs:send_named_float("LCTRL", self._local_control or -1)
    gcs:send_named_float("GPSOK", self._gps_ok or -1)
    gcs:send_named_float("ARMED", self._armed or -1)
    return ret
end

return spy
'''


def crc16_ccitt(data, crc=0xFFFF):
    '''same algorithm as AP_Math crc16_ccitt (poly 0x1021, MSB first)'''
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
    return crc


def dronecan_scalar_bits(value, nbits):
    '''bits of one DroneCAN scalar, as libcanard canardEncodeScalar lays them out'''
    nbytes = 1 if nbits <= 8 else 2 if nbits <= 16 else 4 if nbits <= 32 else 8
    raw = bytearray((value & ((1 << (8 * nbytes)) - 1)).to_bytes(nbytes, 'little'))
    if nbits % 8:
        raw[nbits // 8] = (raw[nbits // 8] << (8 - nbits % 8)) & 0xFF
    bits = []
    for b in raw:
        bits.extend((b >> i) & 1 for i in range(7, -1, -1))
    return bits[:nbits]


def float16_bits(value):
    return int.from_bytes(struct.pack('<e', value), 'little')


def dronecan_esc_status_payload(voltage, current, temperature_k, rpm, esc_index, error_count=0, power_pct=0):
    '''uavcan.equipment.esc.Status (ID 1034) payload'''
    fields = [(error_count, 32), (float16_bits(voltage), 16), (float16_bits(current), 16),
              (float16_bits(temperature_k), 16), (rpm, 18), (power_pct, 7), (esc_index, 5)]
    bits = []
    for (v, n) in fields:
        bits.extend(dronecan_scalar_bits(v, n))
    while len(bits) % 8:
        bits.append(0)
    return bytes(int(''.join(str(b) for b in bits[i:i+8]), 2) for i in range(0, len(bits), 8))


def dronecan_frames(data_type_id, signature, payload, source_node, transfer_id, priority=16):
    '''split one DroneCAN broadcast into CAN frames: (29-bit id, data)'''
    can_id = (priority << 24) | (data_type_id << 8) | source_node
    tid = transfer_id & 0x1F
    if len(payload) <= 7:
        return [(can_id, payload + bytes([0xC0 | tid]))]
    crc = crc16_ccitt(signature.to_bytes(8, 'little') + payload)
    data = crc.to_bytes(2, 'little') + payload
    frames = []
    toggle = 0
    for i in range(0, len(data), 7):
        chunk = data[i:i+7]
        tail = tid | (toggle << 5)
        if i == 0:
            tail |= 0x80
        if i + 7 >= len(data):
            tail |= 0x40
        frames.append((can_id, chunk + bytes([tail])))
        toggle ^= 1
    return frames


ACTUATOR_ARRAY_ID = 1010    # uavcan.equipment.actuator.ArrayCommand
# actuator_id of the reverse passthrough (SERVOn_FUNCTION 57 = RCIN7) = servo number:
# 3 on the vehicle, 5 in this simulation (SIM_ADAPTATIONS)
REVERSE_ACTUATOR_ID = 5
ESC_STATUS_ID = 1034
ESC_STATUS_SIGNATURE = 0xA9AF28AEA2FBB254
PI_NODE_ID = 20
ESC_STATUS_PERIOD = 0.1     # s, simulated time


class FakePi:
    '''Lower control layer (Raspberry Pi) on SITL's multicast CAN bus.

    Sends PI_STATUS (id 17) every PI_PERIOD seconds of simulated time:
      byte0 joystick active, byte1 real handbrake state.
    Receives ARDU_STATUS (id 10): byte0 handbrake request, byte1 go home.
    All timing uses the simulated clock, so the model behaves the same at any
    speedup.

    Brake model (table 5.8 / section 4.4.1):
      joystick active          -> brake follows the joystick brake button only
      no ARDU_STATUS for 3 s   -> brake
      otherwise                -> brake if (request and not go_home)
    The brake button is part of the joystick and only works while the
    joystick is active.
    The physical brake follows its target after PI_BRAKE_DELAY seconds; it is
    normally closed, so it starts engaged.
    '''
    GROUP = '239.65.82.0'
    PORT = 57732
    MAGIC = 0x2934
    PI_STATUS_ID = 17
    ARDU_STATUS_ID = 10
    CAN_EFF = 0x80000000

    def __init__(self, time_fn):
        self.time_fn = time_fn
        self.lock = threading.Lock()
        self.joystick = False
        self.button = False
        self.link_up = True          # False: CAN wire cut, nothing in or out
        self.brake = True
        self.brake_log = []          # (t, state)
        self.frames = []             # (t, request, go_home)
        self.bad_frames = 0
        self.last_rx_t = None
        self.last_req = True
        self.last_home = False
        self._target = True
        self._target_since = None
        self._last_tx = None
        # lower layer motor controller status, sent as uavcan.equipment.esc.Status
        # reverse: RC7 arrives as an actuator command; the Pi drives backwards when it is
        # negative, except while go_home is set or the joystick is in control
        self.reverse_cmd = None          # last reverse command value (-1 .. 1)
        self.reverse_cmd_t = None
        self.reverse_cmd_log = []        # (t, value) on change
        self.reverse = False             # direction the Pi actually drives: True = backwards
        self.reverse_log = []            # (t, state)
        self._rx_transfers = {}          # DroneCAN multi-frame reassembly
        self.battery_v = 25.2
        self.motor_temp_c = 45.0
        self._last_esc_tx = None
        self._esc_tid = 0
        self._running = False
        self._thread = None

    def start(self):
        iface = os.environ.get('SITL_MULTICAST_IF_ADDR', '127.0.0.1')
        port = int(os.environ.get('SITL_CAN_MCAST_PORT', self.PORT))
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx.bind((self.GROUP, port))
        mreq = struct.pack('4s4s', socket.inet_aton(self.GROUP), socket.inet_aton(iface))
        self.rx.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
        self.rx.settimeout(0.01)
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self.tx.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(iface))
        self.tx.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 1)
        self.tx.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
        self.tx_addr = (self.GROUP, port)
        self._running = True
        self._thread = threading.Thread(target=self._loop, name='FakePi', daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(2)
        for s in ('rx', 'tx'):
            if hasattr(self, s):
                getattr(self, s).close()

    def set(self, **kwargs):
        with self.lock:
            for k, v in kwargs.items():
                setattr(self, k, v)

    def _send(self, msg_id, data):
        body = struct.pack('<HI', 0, msg_id) + bytes(data)
        pkt = struct.pack('<HH', self.MAGIC, crc16_ccitt(body)) + body
        self.tx.sendto(pkt, self.tx_addr)

    def _send_esc_status(self):
        payload = dronecan_esc_status_payload(self.battery_v, 0.0, self.motor_temp_c + 273.15, 0, 0)
        for (can_id, data) in dronecan_frames(ESC_STATUS_ID, ESC_STATUS_SIGNATURE, payload, PI_NODE_ID, self._esc_tid):
            self._send(can_id | self.CAN_EFF, data)
        self._esc_tid = (self._esc_tid + 1) & 0x1F

    def _parse(self, pkt):
        if len(pkt) < 10:
            return None
        magic, crc, flags, msg_id = struct.unpack('<HHHI', pkt[:10])
        if magic != self.MAGIC:
            return None
        if crc != crc16_ccitt(pkt[4:]):
            self.bad_frames += 1
            return None
        return msg_id, pkt[10:]

    def _dronecan_rx(self, can_id, data, now):
        '''reassemble DroneCAN broadcasts; handle actuator ArrayCommand'''
        if not data:
            return
        dtid = (can_id >> 8) & 0xFFFF
        if dtid != ACTUATOR_ARRAY_ID:
            return
        tail = data[-1]
        key = (can_id & 0x7F, tail & 0x1F)
        sot, eot = bool(tail & 0x80), bool(tail & 0x40)
        if sot and eot:
            payload = bytes(data[:-1])
        else:
            if sot:
                self._rx_transfers[key] = bytearray(data[2:-1])   # skip the transfer CRC
                return
            buf = self._rx_transfers.get(key)
            if buf is None:
                return
            buf.extend(data[:-1])
            if not eot:
                return
            payload = bytes(self._rx_transfers.pop(key))
        # tail array optimisation: no length prefix, 4 bytes per command
        for off in range(0, len(payload) - 3, 4):
            act_id, _ctype = payload[off], payload[off + 1]
            value = struct.unpack('<e', payload[off + 2:off + 4])[0]
            if act_id == REVERSE_ACTUATOR_ID:
                if self.reverse_cmd is None or (value < 0) != (self.reverse_cmd < 0):
                    self.reverse_cmd_log.append((now, value))
                self.reverse_cmd = value
                self.reverse_cmd_t = now

    def _reverse_target(self, now):
        if self.joystick:
            return False        # the joystick has its own direction
        if self.reverse_cmd_t is None or now - self.reverse_cmd_t > PI_TIMEOUT:
            return False
        if self.last_home:
            return False        # go_home: reverse is discarded
        return self.reverse_cmd < 0

    @staticmethod
    def _flag(b):
        return {0: False, 255: True}.get(b)

    def _brake_target(self, now):
        if self.joystick:
            return self.button
        if self.last_rx_t is None or now - self.last_rx_t > PI_TIMEOUT:
            return True
        return self.last_req and not self.last_home

    def _loop(self):
        while self._running:
            try:
                pkt = self.rx.recv(128)
            except socket.timeout:
                pkt = None
            except OSError:
                break
            try:
                now = self.time_fn()
            except Exception:
                continue
            with self.lock:
                if pkt is not None and self.link_up:
                    parsed = self._parse(pkt)
                    if parsed is not None and parsed[0] & self.CAN_EFF:
                        self._dronecan_rx(parsed[0] & 0x1FFFFFFF, parsed[1], now)
                    elif parsed is not None and parsed[0] == self.ARDU_STATUS_ID and len(parsed[1]) >= 2:
                        req, home = self._flag(parsed[1][0]), self._flag(parsed[1][1])
                        self.frames.append((now, req, home))
                        self.last_rx_t = now
                        if req is not None:
                            self.last_req = req
                        if home is not None:
                            self.last_home = home
                rev = self._reverse_target(now)
                if rev != self.reverse:
                    self.reverse = rev
                    self.reverse_log.append((now, rev))
                target = self._brake_target(now)
                if target != self._target:
                    self._target = target
                    self._target_since = now
                if self.brake != self._target and self._target_since is not None and \
                        now - self._target_since >= PI_BRAKE_DELAY:
                    self.brake = self._target
                    self.brake_log.append((now, self.brake))
                if self.link_up and self.battery_v is not None and \
                        (self._last_esc_tx is None or now - self._last_esc_tx >= ESC_STATUS_PERIOD or now < self._last_esc_tx):
                    self._last_esc_tx = now
                    self._send_esc_status()
                if self.link_up and (self._last_tx is None or now - self._last_tx >= PI_PERIOD or now < self._last_tx):
                    self._last_tx = now
                    self._send(self.PI_STATUS_ID, [255 if self.joystick else 0, 255 if self.brake else 0])


def crc8_dvb_s2(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


class ELRSReceiver:
    '''ELRS receiver on the flight controller's CRSF serial port (SERIAL2, RCIN).

    Sends RC channel frames and link statistics, answers the flight
    controller's device ping as an ELRS receiver and decodes the ArduPilot
    passthrough telemetry the flight controller sends back, i.e. what the
    transmitter's widget receives.
    '''
    RC_PERIOD = 0.01            # s, wall clock (test runs at SIM_SPEEDUP 1)
    LINK_STATS_PERIOD = 0.2
    ELRS_RF_MODE_150HZ = 5

    def __init__(self, port, time_fn, rc_values):
        self.port = port
        self.time_fn = time_fn
        self.rc_values = rc_values      # shared with the test: the sticks/switches the operator holds
        self.lock = threading.Lock()
        self.passthrough = {}       # appid -> (t, data)
        self.history = []           # (t, appid, data)
        self.battery_frames = []    # (t, voltage V) from the standard CRSF battery frame
        self.device_info_sent = 0
        self.frames_seen = {}
        self._buf = bytearray()
        self._running = False

    def start(self):
        self.sock = None
        for _ in range(100):
            try:
                self.sock = socket.create_connection(('127.0.0.1', self.port), timeout=1)
                break
            except OSError:
                time.sleep(0.1)
        if self.sock is None:
            raise NotAchievedException("could not connect to the CRSF serial port")
        self.sock.settimeout(0.002)
        self._running = True
        self._thread = threading.Thread(target=self._loop, name='ELRS', daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        self._thread.join(2)
        self.sock.close()

    @staticmethod
    def frame(ftype, payload, address=0xC8):
        body = bytes([ftype]) + bytes(payload)
        return bytes([address, len(body) + 1]) + body + bytes([crc8_dvb_s2(body)])

    def rc_frame(self):
        bits = 0
        for i in range(16):
            pwm = self.rc_values.get(i + 1, 1500)
            ticks = int(round((pwm - 1500) * 8 / 5.0 + 992))
            bits |= (max(0, min(2047, ticks)) & 0x7FF) << (11 * i)
        return self.frame(0x16, bits.to_bytes(22, 'little'))

    def link_stats_frame(self):
        return self.frame(0x14, bytes([40, 40, 100, 10, 0, self.ELRS_RF_MODE_150HZ, 3, 40, 100, 10]))

    def device_info_frame(self):
        payload = bytes([0xC8, 0xEC]) + b'ELRS RX\x00' + b'ELRS' + bytes(4) + bytes([0, 0, 3, 0]) + bytes([0, 0])
        return self.frame(0x29, payload)

    def _handle(self, ftype, payload):
        now = self.time_fn()
        self.frames_seen[ftype] = self.frames_seen.get(ftype, 0) + 1
        if ftype == 0x28:
            # device ping from the flight controller
            self.sock.sendall(self.device_info_frame())
            self.device_info_sent += 1
        elif ftype in (0x80, 0x7F) and payload:
            sub = payload[0]
            packets = []
            if sub == 0xF0 and len(payload) >= 7:
                packets.append(struct.unpack('<HI', payload[1:7]))
            elif sub == 0xF2 and len(payload) >= 2:
                for i in range(payload[1]):
                    off = 2 + 6 * i
                    if off + 6 <= len(payload):
                        packets.append(struct.unpack('<HI', payload[off:off+6]))
            with self.lock:
                for (appid, data) in packets:
                    self.passthrough[appid] = (now, data)
                    self.history.append((now, appid, data))
        elif ftype == 0x08 and len(payload) >= 2:
            with self.lock:
                self.battery_frames.append((now, int.from_bytes(payload[0:2], 'big') / 10.0))

    def _parse(self):
        while len(self._buf) >= 2:
            length = self._buf[1]
            if length < 2 or length > 62:
                del self._buf[0]
                continue
            if len(self._buf) < length + 2:
                return
            body = bytes(self._buf[2:length + 1])
            crc = self._buf[length + 1]
            if crc8_dvb_s2(body) != crc:
                del self._buf[0]
                continue
            del self._buf[:length + 2]
            self._handle(body[0], body[1:])

    def _loop(self):
        next_rc = next_ls = time.time()
        while self._running:
            t = time.time()
            try:
                if t >= next_rc:
                    self.sock.sendall(self.rc_frame())
                    next_rc = t + self.RC_PERIOD
                if t >= next_ls:
                    self.sock.sendall(self.link_stats_frame())
                    next_ls = t + self.LINK_STATS_PERIOD
            except OSError:
                break
            try:
                data = self.sock.recv(4096)
                if not data:
                    break
                self._buf.extend(data)
                self._parse()
            except socket.timeout:
                pass
            except OSError:
                break

    def value(self, appid):
        with self.lock:
            v = self.passthrough.get(appid)
        return None if v is None else v[1]

    def value_after(self, appid, t0):
        with self.lock:
            vals = [d for (t, a, d) in self.history if a == appid and t >= t0]
        return vals[-1] if vals else None


APPID = {'HBRK': 0x500E, 'MOTOR_TEMP': 0x500F, 'GPSOK': 0x5010, 'LCTRL': 0x5011, 'ARMED': 0x5012, 'BATTMV': 0x5013}


class AutoTestRoverHybrid(rover.AutoTestRover):

    def __init__(self, binary, *args, **kwargs):
        if HYBRID_BINARY:
            binary = os.path.abspath(HYBRID_BINARY)
        super().__init__(binary, *args, **kwargs)

    def rc_fs_timeout(self):
        '''seconds without RC frames before ArduRover declares the RC failsafe'''
        value = getattr(self, 'vehicle_param_values', {}).get('RC_FS_TIMEOUT')
        return float(value) if value is not None else RC_LOSS_DETECT_46

    def default_speedup(self):
        return int(os.environ.get('HYBRID_SPEEDUP', 10))

    def log_name(self):
        return "RoverHybrid"

    def vehicleinfo_key(self):
        return "Rover"

    # ------------------------------------------------------------------
    # environment
    # ------------------------------------------------------------------

    def _write_param_files(self, gps):
        vehicle = {}
        with open(VEHICLE_PARAMS) as f:
            for line in f:
                line = line.strip().replace('\t', ',')
                if not line or line.startswith('#'):
                    continue
                name, value = [x.strip() for x in line.split(',')[:2]]
                if name.startswith(('SIM_', 'STAT_')) or name in ('FORMAT_VERSION', 'SYSID_SW_MREV', 'SYSID_SW_TYPE'):
                    continue
                vehicle[name] = value
        vpath = os.path.abspath('hybrid_vehicle.parm')
        with open(vpath, 'w') as f:
            for k in sorted(vehicle):
                f.write('%s %s\n' % (k, vehicle[k]))
        sim = dict(SIM_ADAPTATIONS)
        sim['SIM_GPS1_ENABLE'] = 1 if gps else 0
        # the same settings under their ArduPilot 4.6 names (each version ignores the other's)
        sim['SIM_GPS_TYPE'] = sim['SIM_GPS1_TYPE']
        sim['SIM_GPS_HDG'] = sim['SIM_GPS1_HDG']
        sim['SIM_GPS_DISABLE'] = 0 if gps else 1
        spath = os.path.abspath('hybrid_sim.parm')
        with open(spath, 'w') as f:
            for k, v in sim.items():
                f.write('%s %s\n' % (k, v))
        self.vehicle_param_values = vehicle
        return [vpath, spath]

    def _install(self, name, content=None, source=None, module=False):
        if os.path.realpath('scripts') == os.path.realpath(SCRIPTS_SRC):
            # autotest installs into ./scripts and deletes what it installed afterwards
            raise NotAchievedException("run from another directory: ./scripts is the script source "
                                       "(%s) and would be overwritten and deleted" % SCRIPTS_SRC)
        dest = os.path.join('scripts', 'modules', name) if module else os.path.join('scripts', name)
        os.makedirs(os.path.dirname(dest), exist_ok=True)
        if source is not None:
            shutil.copy(source, dest)
        else:
            with open(dest, 'w') as f:
                f.write(content)
        if module:
            self.context_get().installed_modules.append(name)
        else:
            self.context_get().installed_scripts.append(name)

    def _hook(self, mav, m):
        t = m.get_type()
        try:
            now = self.get_sim_time_cached()
        except Exception:
            return
        if t == 'HEARTBEAT':
            if m.type != mavutil.mavlink.MAV_TYPE_GROUND_ROVER or m.get_srcComponent() != 1:
                return
            armed = bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if not self.mode_log or self.mode_log[-1][1] != m.custom_mode:
                self.mode_log.append((now, m.custom_mode))
            if not self.arm_log or self.arm_log[-1][1] != armed:
                self.arm_log.append((now, armed))
        elif t == 'NAMED_VALUE_FLOAT':
            name = m.name.rstrip('\x00') if isinstance(m.name, str) else m.name
            self.telem[name] = (now, m.value)
            hist = self.telem_log.setdefault(name, [])
            if not hist or hist[-1][1] != m.value:
                hist.append((now, m.value))
        elif t == 'STATUSTEXT':
            self.texts.append((now, m.text))
        elif t == 'PARAM_VALUE':
            if m.param_id.rstrip('\x00') == 'SIM_RC_FAIL':
                self.rcfail_log.append((now, m.param_value))

    def boot(self, gps=True, main_lua_content=None, extra_params=None, script_ok=True, elrs_port=None):
        '''start SITL with the vehicle parameters, the scripts and the fake Pi'''
        defaults = self.model_defaults_filepath(self.frame) + self._write_param_files(gps)
        if extra_params:
            path = os.path.abspath('hybrid_extra.parm')
            with open(path, 'w') as f:
                for k, v in extra_params.items():
                    f.write('%s %s\n' % (k, v))
            defaults.append(path)
        if main_lua_content is None and ECHO_MS is not None:
            src = open(os.path.join(SCRIPTS_SRC, 'main.lua')).read()
            new, n = re.subn(r'local BRAKE_ECHO_MS(\s*)=\s*\d+', 'local BRAKE_ECHO_MS\\1= %d' % int(ECHO_MS), src)
            if n != 1:
                raise NotAchievedException("BRAKE_ECHO_MS not found in main.lua")
            self.progress("main.lua copy with BRAKE_ECHO_MS = %s" % ECHO_MS)
            main_lua_content = new
        if main_lua_content is None:
            self._install('main.lua', source=os.path.join(SCRIPTS_SRC, 'main.lua'))
        else:
            self._install('main.lua', content=main_lua_content)
        self._install('arm-disarm.lua', source=os.path.join(SCRIPTS_SRC, 'arm-disarm.lua'))
        self._install('elrs_custom_telem_real.lua', source=ELRS_MODULE_SRC, module=True)
        self._install('elrs_custom_telem.lua', content=SPY_MODULE, module=True)

        self.mode_log, self.arm_log, self.telem, self.telem_log, self.texts = [], [], {}, {}, []
        self.rcfail_log = []
        self.rc_state = dict(BASE_RC)
        self.set_rc_from_map(BASE_RC, timeout=None)
        if elrs_port is not None:
            # the ELRS receiver on SERIAL2 is the only RC input, as on the vehicle
            extra = dict(extra_params or {})
            # CRSF only: SITL's own RC input would win detection
            extra['RC_PROTOCOLS'] = int(os.environ.get('HYBRID_RC_PROTOCOLS', 512))
            path = os.path.abspath('hybrid_elrs.parm')
            with open(path, 'w') as f:
                for k, v in extra.items():
                    f.write('%s %s\n' % (k, v))
            defaults.append(path)
        self.customise_SITL_commandline(['--serial2=tcp:%u' % elrs_port] if elrs_port is not None else [],
                                        defaults_filepath=defaults, wipe=True)
        self.elrs = None
        if elrs_port is not None:
            mav0 = self.mav
            self.elrs = ELRSReceiver(elrs_port, lambda: (mav0.messages['SYSTEM_TIME'].time_boot_ms * 1.0e-3
                                                         if 'SYSTEM_TIME' in mav0.messages else 0.0),
                                     self.rc_state)
            self.elrs.start()
        self.install_message_hook_context(self._hook)
        self.set_rc_from_map(BASE_RC)
        self.set_message_rate_hz('HEARTBEAT', 10)
        self.set_message_rate_hz('SYSTEM_TIME', 40)

        mav = self.mav
        self.pi = FakePi(lambda: mav.messages['SYSTEM_TIME'].time_boot_ms * 1.0e-3)
        self.pi.start()
        if not script_ok:
            # main.lua is not expected to run; wait for the sensors to settle
            self.delay_sim_time(30, "sensors settle")
            return
        if self.wait_until(lambda: len(self.pi.frames) >= 3, 60) is None:
            raise NotAchievedException("no ARDU_STATUS frames from main.lua on the CAN bus")
        if gps:
            self.wait_ready_to_arm()
            self.upload_simple_relhome_mission([
                (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 25, 0, 0),
                (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 25, 25, 0),
                (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 25, 0),
                (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 0, 0),
            ])
        else:
            self.delay_sim_time(10, "sensors settle without GNSS")
        self.spin(1)

    def stop_pi(self):
        pi = getattr(self, 'pi', None)
        if pi is not None:
            pi.stop()
            self.pi = None
        rx = getattr(self, 'elrs', None)
        if rx is not None:
            rx.stop()
            self.elrs = None

    # ------------------------------------------------------------------
    # time / observation helpers
    # ------------------------------------------------------------------

    def t(self):
        return self.get_sim_time_cached()

    def spin(self, seconds):
        '''let simulated time pass while processing messages'''
        t0 = self.get_sim_time()
        while self.get_sim_time(drain_mav=False) < t0 + seconds:
            pass
        return t0

    def wait_until(self, pred, timeout):
        '''sim time at which pred() first became true, None on timeout'''
        t0 = self.get_sim_time()
        while True:
            t = self.get_sim_time(drain_mav=False)
            if pred():
                return t
            if t - t0 > timeout:
                return None

    def mode(self):
        return self.mode_log[-1][1] if self.mode_log else None

    def mode_at(self, t):
        m = None
        for (tt, mm) in self.mode_log:
            if tt > t:
                break
            m = mm
        return m

    def mode_entry_after(self, t0, mode):
        '''time the vehicle was first seen in mode at or after t0'''
        if self.mode_at(t0) == mode:
            return t0
        for (tt, mm) in self.mode_log:
            if tt >= t0 and mm == mode:
                return tt
        return None

    def wait_mode_t(self, mode, timeout, t0=None):
        if t0 is None:
            t0 = self.t()
        r = self.wait_until(lambda: self.mode_entry_after(t0, mode) is not None, timeout)
        if r is None:
            return None
        return self.mode_entry_after(t0, mode)

    def modes_between(self, t0, t1):
        '''list of (mode, seconds spent) in [t0, t1] in order'''
        out = []
        cur = self.mode_at(t0)
        tcur = t0
        for (tt, mm) in self.mode_log:
            if tt <= t0:
                continue
            if tt > t1:
                break
            out.append((cur, tt - tcur))
            cur, tcur = mm, tt
        out.append((cur, t1 - tcur))
        return [(MODE_NAMES.get(m, m), round(d, 2)) for (m, d) in out]

    def time_in_mode(self, t0, t1, mode):
        name = MODE_NAMES.get(mode, mode)
        return sum(d for (m, d) in self.modes_between(t0, t1) if m == name)

    def frames(self, t0=None, t1=None):
        with self.pi.lock:
            fr = list(self.pi.frames)
        return [f for f in fr if (t0 is None or f[0] >= t0) and (t1 is None or f[0] <= t1)]

    def last_frame(self):
        fr = self.frames()
        return fr[-1] if fr else None

    def first_frame_after(self, t0, pred):
        for f in self.frames(t0):
            if pred(f):
                return f[0]
        return None

    def wait_frame(self, pred, timeout, t0=None):
        if t0 is None:
            t0 = self.t()
        r = self.wait_until(lambda: self.first_frame_after(t0, pred) is not None, timeout)
        return None if r is None else self.first_frame_after(t0, pred)

    def telem_value(self, name):
        v = self.telem.get(name)
        return None if v is None else v[1]

    def telem_first_after(self, name, t0, value):
        for (tt, v) in self.telem_log.get(name, []):
            if tt >= t0 and v == value:
                return tt
        cur = None
        for (tt, v) in self.telem_log.get(name, []):
            if tt <= t0:
                cur = v
        return t0 if cur == value else None

    def pi_brake(self):
        with self.pi.lock:
            return self.pi.brake

    def text_seen(self, needle, t0):
        return any(needle in txt for (tt, txt) in self.texts if tt >= t0)

    # ------------------------------------------------------------------
    # actions
    # ------------------------------------------------------------------

    def rc(self, chan, pwm, wait=True):
        self.rc_state[chan] = pwm
        self.set_rc(chan, pwm, timeout=(20 if wait else None))

    def select_mode(self, mode):
        '''the RC operator moves the mode switch (AUTO comes from the GCS)'''
        if mode == AUTO:
            return self.gcs_mode(AUTO)
        positions = MODE_PWM_ALT[mode]
        cur = self.rc_state.get(RC_MODE)
        if cur in positions:
            others = [p for p in positions if p != cur]
            if not others:
                # only one position (SmartRTL): step through a Hold position first
                self.rc(RC_MODE, 1555)
                self.spin(0.5)
                others = positions
            pwm = others[0]
        else:
            pwm = positions[0]
        t0 = self.t()
        self.rc(RC_MODE, pwm)
        return t0

    def gcs_mode(self, mode):
        t0 = self.t()
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                     p1=mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, p2=mode)
        return t0

    def _set_rc_fail(self, value):
        '''set SIM_RC_FAIL; return the sim time the vehicle confirmed it'''
        t_before = self.t()
        self.set_parameter('SIM_RC_FAIL', value)
        for (tt, v) in self.rcfail_log:
            if tt >= t_before and v == value:
                return tt
        return t_before

    def rc_lose(self):
        return self._set_rc_fail(1)

    def rc_restore(self):
        self.rc(RC_THROTTLE, 1500, wait=False)
        return self._set_rc_fail(0)

    def joystick(self, on):
        t0 = self.t()
        self.pi.set(joystick=on)
        return t0

    def reverse_switch(self, on):
        t0 = self.t()
        self.rc(RC_REVERSE, REVERSE_ON_PWM if on else REVERSE_OFF_PWM)
        return t0

    def pi_reverse(self):
        return self.pi.reverse

    def reverse_seen(self, t0, t1=None):
        '''did the Pi drive backwards at any time in [t0, t1]'''
        t1 = self.t() if t1 is None else t1
        state = False
        for (tt, v) in self.pi.reverse_log:
            if tt <= t0:
                state = v
            elif tt <= t1 and v:
                return True
        return state

    def reverse_time(self, t0, t1=None):
        '''seconds the Pi drove backwards in [t0, t1]'''
        t1 = self.t() if t1 is None else t1
        total, state, since = 0.0, False, t0
        for (tt, v) in self.pi.reverse_log:
            if tt <= t0:
                state = v
                continue
            if tt > t1:
                break
            if state:
                total += tt - since
            state, since = v, tt
        if state:
            total += t1 - since
        return round(min(total, t1 - t0), 2)

    def pi_button(self, on):
        t0 = self.t()
        self.pi.set(button=on)
        return t0

    def arm(self):
        self.arm_vehicle()
        self.spin(1)

    def drive_out(self, seconds=6):
        '''drive away from home in MANUAL so SmartRTL has a path to follow'''
        self.select_mode(MANUAL)
        self.wait_mode('MANUAL', timeout=10)
        self.spin(1.0)
        self.rc(RC_THROTTLE, 1800)
        self.spin(seconds)
        self.rc(RC_THROTTLE, 1500)
        self.spin(3)
        d = self.distance_to_home()
        self.progress("drove %.1f m from home" % d)
        return d

    def gcs_arm_check_fails(self, timeout=10):
        '''try to arm from the GCS; return the prearm text if refused, None if armed'''
        t0 = self.t()
        self.send_cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=1)
        r = self.wait_until(lambda: self.armed(cached=True, poll=False) or
                            any('PreArm' in x or 'Arm:' in x for (tt, x) in self.texts if tt >= t0), timeout)
        if r is not None and self.armed(cached=True, poll=False):
            return None
        return [x for (tt, x) in self.texts if tt >= t0 and ('PreArm' in x or 'Arm' in x)]

    # ------------------------------------------------------------------
    # result recording
    # ------------------------------------------------------------------

    @contextlib.contextmanager
    def case(self, tid, table, title, expected, coverage='SITL'):
        self.cur = dict(id=tid, table=table, title=title, expected=expected, coverage=coverage,
                        checks=[], measurements={}, notes=[], verdict=None)
        error = None
        try:
            yield
        except Exception as e:
            error = '%s: %s' % (type(e).__name__, e)
            self.cur['error'] = error
            raise
        finally:
            self.cleanup_case()
            failed = [c for c in self.cur['checks'] if not c['ok']]
            self.cur['verdict'] = 'ERROR' if error else ('FAIL' if failed else 'PASS')
            with open(RESULTS_FILE, 'a') as f:
                f.write(json.dumps(self.cur) + '\n')
        if failed:
            raise NotAchievedException('%s: %s' % (tid, '; '.join(c['desc'] for c in failed)))

    def cleanup_case(self):
        '''leave the vehicle disarmed with RC back, as autotest requires'''
        self.stop_pi()
        try:
            if self.get_parameter('SIM_RC_FAIL', verbose=False) != 0:
                self.set_parameter('SIM_RC_FAIL', 0)
            self.set_rc_from_map(BASE_RC, timeout=None)
            if self.armed():
                self.disarm_vehicle(force=True)
        except Exception as e:
            self.progress('cleanup failed: %s' % e)

    def check(self, desc, ok, observed=''):
        ok = bool(ok)
        self.cur['checks'].append(dict(desc=desc, ok=ok, observed=str(observed)))
        self.progress('%s CHECK %s: %s (%s)' % (self.cur['id'], 'OK' if ok else 'FAILED', desc, observed))

    def measure(self, name, value, unit='s'):
        if isinstance(value, float):
            value = round(value, 2)
        self.cur['measurements'][name] = '%s %s' % (value, unit) if value is not None else 'not observed'

    def note(self, text):
        self.cur['notes'].append(text)

    def dt(self, t0, t1):
        return None if (t0 is None or t1 is None) else round(t1 - t0, 2)

    def check_frames(self, desc, t0, t1, req=None, home=None):
        '''every ARDU_STATUS frame in [t0, t1] has the given values'''
        fr = self.frames(t0, t1)
        bad = [f for f in fr if (req is not None and f[1] != req) or (home is not None and f[2] != home)]
        self.check(desc, fr and not bad,
                   '%u frames, %u not matching%s' % (len(fr), len(bad),
                                                      (', first at +%.1fs' % (bad[0][0] - t0)) if bad else ''))

    def check_mode(self, desc, mode):
        self.check(desc, self.mode() == mode, 'mode %s' % MODE_NAMES.get(self.mode(), self.mode()))

    def check_mode_window(self, desc, t0, t1, mode):
        seq = self.modes_between(t0, t1)
        name = MODE_NAMES.get(mode, mode)
        self.check(desc, all(m == name for (m, d) in seq), seq)

    def check_last_frame(self, desc, req=None, home=None):
        f = self.last_frame()
        ok = f is not None and (req is None or f[1] == req) and (home is None or f[2] == home)
        self.check(desc, ok, 'last ARDU_STATUS hb=%s home=%s' % (f[1], f[2]) if f else 'no frame')

    # ------------------------------------------------------------------
    # Table 6.1: disarmed vehicle and on-board joystick
    # ------------------------------------------------------------------

    def T01_DisarmedHandbrake(self):
        '''T1: disarmed vehicle requests the handbrake, no go-home'''
        with self.case('T1', 'joy', 'Disarmed vehicle',
                       'Handbrake request (HBRK) active, vehicle held by the handbrake; no go-home flag.'):
            self.boot()
            t0 = self.spin(4)
            t1 = self.t()
            self.check('vehicle disarmed', not self.armed())
            self.check_frames('ARDU_STATUS hb=1, home=0 in every frame', t0, t1, req=True, home=False)
            self.check('telemetry HBRK = 1', self.telem_value('HBRK') == 1, self.telem_value('HBRK'))
            self.check('Pi brake engaged (model)', self.pi_brake())

    def T02_DisarmedRCLoss(self):
        '''T2: no go-home after RC loss while disarmed'''
        with self.case('T2', 'joy', 'Disarmed vehicle, RC lost (GNSS ok)',
                       'No return-to-home after RC loss, handbrake stays engaged.'):
            self.boot()
            t0 = self.rc_lose()
            self.spin(8)
            t1 = self.t()
            self.check('vehicle still disarmed', not self.armed())
            self.check('SmartRTL never entered', self.time_in_mode(t0, t1, SMART_RTL) == 0, self.modes_between(t0, t1))
            self.check_frames('ARDU_STATUS hb=1, home=0 for 8 s', t0, t1, req=True, home=False)
            self.check('Pi brake engaged (model)', self.pi_brake())

    def T03_JoystickForcesHold(self):
        '''T3: joystick activation forces Hold from MANUAL, AUTO and SmartRTL'''
        with self.case('T3', 'joy', 'Armed, MANUAL / AUTO / SmartRTL, joystick activated',
                       'Vehicle switches to HOLD (running AUTO or SmartRTL aborted), LCTRL = 1; joystick has control.'):
            self.boot()
            self.arm()
            self.drive_out()
            for mode in (MANUAL, AUTO, SMART_RTL):
                name = MODE_NAMES[mode]
                self.select_mode(mode)
                if self.wait_mode_t(mode, 10) is None:
                    raise NotAchievedException("could not enter %s" % name)
                self.spin(2.5)
                t0 = self.joystick(True)
                th = self.wait_mode_t(HOLD, 5, t0)
                self.measure('%s -> HOLD after joystick' % name, self.dt(t0, th))
                self.check('%s: HOLD after joystick activation' % name, th is not None and th - t0 <= 1.0,
                           'after %s s' % self.dt(t0, th))
                tl = self.wait_until(lambda: self.telem_value('LCTRL') == 1, 3)
                self.check('%s: telemetry LCTRL = 1' % name, tl is not None, self.telem_value('LCTRL'))
                t1 = self.spin(3)
                self.check_frames('%s: no go-home while joystick active' % name, t0 + 0.5, self.t(), home=False)
                self.check_mode('%s: still HOLD 3 s later' % name, HOLD)
                self.joystick(False)
                self.spin(1.5)
                # operator takes over again for the next sub-case
                self.select_mode(MANUAL)
                self.wait_mode('MANUAL', timeout=10)
                self.spin(1)

    def T04_JoystickBlocksRCModeChange(self):
        '''T4: RC mode changes are overridden while the joystick is active'''
        with self.case('T4', 'joy', 'Armed, HOLD, joystick active, RC ok',
                       'RC operator mode change has no effect, upper layer restores HOLD every cycle.'):
            self.boot()
            self.arm()
            self.joystick(True)
            self.wait_mode_t(HOLD, 5)
            self.spin(1)
            for mode in (MANUAL, SMART_RTL):
                name = MODE_NAMES[mode]
                t0 = self.select_mode(mode)
                self.spin(4)
                t1 = self.t()
                outside = (t1 - t0) - self.time_in_mode(t0, t1, HOLD)
                self.measure('time outside HOLD after selecting %s' % name, outside)
                self.check('%s selected: back in HOLD, at most one cycle outside' % name,
                           self.mode() == HOLD and outside <= 2 * TICK + 0.2, self.modes_between(t0, t1))
                self.check_frames('%s selected: no go-home' % name, t0, t1, home=False)
                self.select_mode(HOLD)
                self.spin(1)

    def T05_JoystickOwnsHandbrake(self):
        '''T5: while the joystick is active its button controls the brake'''
        with self.case('T5', 'joy', 'Armed, HOLD, joystick active, handbrake from the joystick button',
                       'The joystick button controls the handbrake, the RC handbrake switch has no effect.',
                       coverage='SITL + Pi model'):
            self.boot()
            self.arm()
            self.joystick(True)
            self.wait_mode_t(HOLD, 5)
            self.spin(2)
            self.check('joystick active, button released: Pi brake released (model)', not self.pi_brake())
            t0 = self.pi_button(True)
            tb = self.wait_until(lambda: self.pi_brake(), 3)
            self.check('button pressed: Pi brake engaged (model)', tb is not None)
            self.measure('button -> brake engaged (model, incl. actuation delay)', self.dt(t0, tb))
            self.pi_button(False)
            tr = self.wait_until(lambda: not self.pi_brake(), 3)
            self.check('button released: Pi brake released (model)', tr is not None)
            # RC handbrake switch while the joystick is active
            t0 = self.t()
            self.rc(RC_HANDBRAKE, 1900)
            self.spin(2)
            self.check('RC handbrake switch: Pi brake still released (model)', not self.pi_brake())
            self.rc(RC_HANDBRAKE, 1000)
            self.spin(1)
            t1 = self.t()
            self.check_mode_window('mode stays HOLD throughout', t0, t1, HOLD)
            self.check_frames('no go-home', t0, t1, home=False)
            # the upper layer must not latch the RC switch while the joystick had control
            self.rc(RC_HANDBRAKE, 1900)
            self.spin(1)
            self.rc(RC_HANDBRAKE, 1000)
            self.spin(1)
            self.joystick(False)
            self.spin(2)
            self.select_mode(MANUAL)
            t2 = self.wait_mode_t(MANUAL, 5)
            self.spin(2)
            self.check('after release: MANUAL selectable, handbrake request 0 (switch not latched)',
                       t2 is not None and self.mode() == MANUAL and self.last_frame()[1] is False,
                       'mode %s, last frame %s' % (MODE_NAMES.get(self.mode()), self.last_frame()))
            self.note('Brake actuation by the joystick button is done by the Pi; here it is covered by the Pi model only.')

    def T06_HoldAfterJoystickRelease(self):
        '''T6: HOLD persists after joystick release until operator selects a mode'''
        with self.case('T6', 'joy', 'Armed, HOLD, joystick released, RC ok',
                       'After release the vehicle stays in HOLD with the handbrake until the RC operator selects another mode.'):
            self.boot()
            self.arm()
            self.select_mode(MANUAL)
            self.wait_mode('MANUAL', timeout=10)
            self.joystick(True)
            self.wait_mode_t(HOLD, 5)
            self.spin(2)
            t0 = self.joystick(False)
            self.spin(6)
            t1 = self.t()
            self.check_mode_window('HOLD for 6 s after release', t0, t1, HOLD)
            self.check_frames('handbrake requested (hb=1) for 6 s after release', t0 + 0.5, t1, req=True)
            self.check('telemetry LCTRL = 0', self.telem_value('LCTRL') == 0, self.telem_value('LCTRL'))
            # the switch is still in MANUAL; the operator moves it away and back
            self.select_mode(HOLD)
            self.spin(1)
            t2 = self.select_mode(MANUAL)
            tm = self.wait_mode_t(MANUAL, 5, t2)
            self.spin(3)
            self.check('operator selects MANUAL: vehicle stays in MANUAL', tm is not None and self.mode() == MANUAL,
                       self.modes_between(t2, self.t()))
            self.check_last_frame('handbrake released (hb=0)', req=False)

    def T07_JoystickBlocksFailsafe(self):
        '''T7: no failsafe go-home while the joystick is active'''
        with self.case('T7', 'joy', 'Armed, HOLD, joystick active, RC lost (GNSS ok)',
                       'While the joystick is active the failsafe does not start return-to-home.'):
            self.boot()
            self.arm()
            self.drive_out()
            self.joystick(True)
            self.wait_mode_t(HOLD, 5)
            self.spin(1)
            t0 = self.rc_lose()
            self.spin(10)
            t1 = self.t()
            self.check_frames('go-home flag never set', t0, t1, home=False)
            self.check_mode('HOLD at the end', HOLD)
            srtl = self.time_in_mode(t0, t1, SMART_RTL)
            self.measure('time spent in SmartRTL', srtl)
            self.check('no SmartRTL lasting more than one cycle', srtl <= 2 * TICK + 0.2, self.modes_between(t0, t1))
            if srtl > 0:
                self.note('ArduRover\'s own RC failsafe (FS_ACTION=4) switched to SmartRTL; main.lua put the '
                          'vehicle back to HOLD within %.1f s. go_home was never sent.' % srtl)

    def T08_FailsafeAfterJoystickRelease(self):
        '''T8: RC lost during joystick use, failsafe 2 s after release'''
        with self.case('T8', 'joy', 'Armed, HOLD, joystick released after RC was lost during its use (GNSS ok)',
                       'If RC was lost while the joystick was in use, SmartRTL starts 2 s after the joystick is released.'):
            self.boot()
            self.arm()
            self.drive_out()
            self.joystick(True)
            self.wait_mode_t(HOLD, 5)
            self.spin(1)
            self.rc_lose()
            self.spin(5)
            t0 = self.joystick(False)
            ts = None
            tw = self.wait_until(lambda: self.mode_entry_after(t0 + 0.6, SMART_RTL) is not None, 8)
            if tw is not None:
                ts = self.mode_entry_after(t0 + 0.6, SMART_RTL)
            th = self.wait_frame(lambda f: f[2] is True, 8, t0)
            self.measure('joystick release -> SmartRTL', self.dt(t0, ts))
            self.measure('joystick release -> go_home=1', self.dt(t0, th))
            # the 2 s are counted in 300 ms ticks from the first tick that sees the release: 1.8 - 2.15 s
            self.check('SmartRTL 2 s after release (1.75 - 3.0 s)', ts is not None and 1.75 <= ts - t0 <= 3.0,
                       self.modes_between(t0, self.t()))
            self.check('go_home=1 sent to the Pi', th is not None)

    def T09_JoystickDuringReturn(self):
        '''T9: joystick during failsafe return: HOLD, no restart until RC returns'''
        with self.case('T9', 'joy', 'Armed, SmartRTL (RC lost), joystick activated then released',
                       'HOLD on activation; after release the vehicle stays in HOLD until RC returns, return-to-home does not restart.'):
            self.boot()
            self.arm()
            self.drive_out()
            self.rc_lose()
            if self.wait_mode_t(SMART_RTL, 8) is None:
                raise NotAchievedException("failsafe SmartRTL did not start")
            self.spin(2)
            t0 = self.joystick(True)
            th = self.wait_mode_t(HOLD, 5, t0)
            self.measure('joystick -> HOLD', self.dt(t0, th))
            self.check('HOLD on joystick activation', th is not None and th - t0 <= 1.0)
            self.spin(2)
            t1 = self.joystick(False)
            self.spin(8)
            t2 = self.t()
            self.check_mode_window('HOLD for 8 s after release (RC still lost)', t1, t2, HOLD)
            self.check_frames('no go-home after release', t1, t2, home=False)
            t3 = self.rc_restore()
            self.spin(4)
            self.check_mode_window('HOLD after RC returns', t3, self.t(), HOLD)

    def T10_RCReturnJoystickKeepsControl(self):
        '''T10: RC returns while the joystick is active'''
        with self.case('T10', 'joy', 'Armed, HOLD, joystick active, RC returns',
                       'When RC returns the joystick keeps control, the vehicle stays in HOLD.'):
            self.boot()
            self.arm()
            self.joystick(True)
            self.wait_mode_t(HOLD, 5)
            self.rc_lose()
            self.spin(5)
            t0 = self.rc_restore()
            self.spin(5)
            t1 = self.t()
            self.check_mode_window('HOLD after RC returns', t0, t1, HOLD)
            self.check('telemetry LCTRL = 1', self.telem_value('LCTRL') == 1, self.telem_value('LCTRL'))
            self.check_frames('no go-home', t0, t1, home=False)

    def T11_EarlierJoystickHoldDoesNotBlockFailsafe(self):
        '''T11: HOLD left over from joystick use does not block the failsafe'''
        with self.case('T11', 'joy', 'Armed, HOLD from earlier joystick use, RC lost (GNSS ok)',
                       'The HOLD left by earlier joystick use does not block the failsafe: SmartRTL after 2 s.'):
            self.boot()
            self.arm()
            self.drive_out()
            self.joystick(True)
            self.wait_mode_t(HOLD, 5)
            self.spin(1)
            self.joystick(False)
            self.spin(3)
            t0 = self.rc_lose()
            ts = self.wait_mode_t(SMART_RTL, 8, t0)
            th = self.wait_frame(lambda f: f[2] is True, 8, t0)
            self.measure('RC loss -> SmartRTL', self.dt(t0, ts))
            self.measure('RC loss -> go_home=1', self.dt(t0, th))
            self.check('SmartRTL 2 s after RC loss (1.9 - 3.5 s)', ts is not None and 1.9 <= ts - t0 <= 3.5,
                       self.modes_between(t0, self.t()))
            self.check('go_home=1 sent to the Pi', th is not None)

    # ------------------------------------------------------------------
    # Table 6.2: handbrake and HOLD with RC link
    # ------------------------------------------------------------------

    def T12_HoldRequestsBrake(self):
        '''T12: HOLD requests the handbrake'''
        with self.case('T12', 'hb', 'Armed, HOLD, RC ok',
                       'In HOLD the handbrake request is active and the brake is engaged.'):
            self.boot()
            self.arm()
            self.select_mode(MANUAL)
            self.wait_mode('MANUAL', timeout=10)
            self.spin(2)
            t0 = self.select_mode(HOLD)
            self.wait_mode_t(HOLD, 5, t0)
            tb = self.wait_until(lambda: self.pi_brake(), 4)
            self.spin(2)
            self.check_frames('hb=1 in HOLD', t0 + 0.7, self.t(), req=True)
            self.check('telemetry HBRK = 1', self.telem_value('HBRK') == 1, self.telem_value('HBRK'))
            self.check('Pi brake engaged (model)', tb is not None)

    def T13_LeavingHoldReleasesBrake(self):
        '''T13: leaving HOLD releases the brake and does not fall back into HOLD'''
        with self.case('T13', 'hb', 'Armed, HOLD, operator selects MANUAL / AUTO / SmartRTL',
                       'Handbrake releases and the vehicle does not return to HOLD (Pi brake report treated as echo for 2.5 s).'):
            self.boot()
            self.arm()
            self.drive_out()
            for mode in (MANUAL, AUTO, SMART_RTL):
                name = MODE_NAMES[mode]
                self.select_mode(HOLD)
                self.wait_mode('HOLD', timeout=10)
                self.wait_until(lambda: self.pi_brake(), 4)
                self.spin(1)
                t0 = self.select_mode(mode)
                tm = self.wait_mode_t(mode, 5, t0)
                self.spin(5)
                t1 = self.t()
                self.check('%s: entered and kept for 5 s' % name,
                           tm is not None and self.time_in_mode(tm, t1, HOLD) == 0, self.modes_between(t0, t1))
                self.check_frames('%s: handbrake request released' % name, tm + 0.7, t1, req=False)
                self.check('%s: Pi brake released (model)' % name, not self.pi_brake())
                if mode == SMART_RTL:
                    self.check_frames('SmartRTL: go_home=1', tm + 0.7, t1, home=True)
                rel = [x for x in self.pi.brake_log if x[0] >= t0 and x[1] is False]
                if rel:
                    self.measure('%s: mode change -> Pi brake released (model)' % name, rel[0][0] - t0)

    def T14_RCHandbrakeForcesHold(self):
        '''T14: RC handbrake switch forces HOLD from AUTO and SmartRTL'''
        with self.case('T14', 'hb', 'Armed, AUTO / SmartRTL, RC handbrake switch engaged',
                       'Engaging the RC handbrake switch immediately switches to HOLD.'):
            self.boot()
            self.arm()
            self.drive_out()
            for mode in (AUTO, SMART_RTL):
                name = MODE_NAMES[mode]
                self.select_mode(mode)
                self.wait_mode_t(mode, 5)
                self.spin(2.5)
                t0 = self.t()
                self.rc(RC_HANDBRAKE, 1900)
                th = self.wait_mode_t(HOLD, 5, t0)
                self.measure('%s: switch -> HOLD' % name, self.dt(t0, th))
                self.check('%s: HOLD within 1 s' % name, th is not None and th - t0 <= 1.0, 'after %s s' % self.dt(t0, th))
                self.spin(2)
                self.check_last_frame('%s: hb=1, home=0' % name, req=True, home=False)
                self.rc(RC_HANDBRAKE, 1000)
                self.spin(1)

    def T15_PiHandbrakeForcesHold(self):
        '''T15: activating the joystick and its brake button forces Hold from AUTO and SmartRTL'''
        with self.case('T15', 'hb', 'Armed, AUTO / SmartRTL, joystick activated and its handbrake button pressed',
                       'The vehicle switches to HOLD, the brake follows the joystick button.',
                       coverage='SITL + Pi model'):
            self.boot()
            self.arm()
            self.drive_out()
            for mode in (AUTO, SMART_RTL):
                name = MODE_NAMES[mode]
                tsel = self.select_mode(mode)
                tm = self.wait_mode_t(mode, 5, tsel)
                self.spin(3)
                self.check('%s: entered and kept before the joystick is activated' % name,
                           tm is not None and self.mode() == mode, self.modes_between(tsel, self.t()))
                t0 = self.t()
                self.pi.set(joystick=True, button=True)
                th = self.wait_mode_t(HOLD, 5, t0)
                self.measure('%s: joystick + button -> HOLD' % name, self.dt(t0, th))
                self.check('%s: HOLD within 1 s' % name, th is not None and th - t0 <= 1.0,
                           self.modes_between(t0, self.t()))
                tb = self.wait_until(lambda: self.pi_brake(), 3)
                self.check('%s: brake engaged by the joystick button (model)' % name, tb is not None)
                self.spin(2)
                self.check_frames('%s: no go-home' % name, t0 + 0.7, self.t(), home=False)
                self.pi.set(joystick=False, button=False)
                self.spin(1.5)

    def T16_HandbrakeBlocksAutoModes(self):
        '''T16: with the RC handbrake engaged AUTO / SmartRTL selection is ineffective'''
        with self.case('T16', 'hb', 'Armed, HOLD, RC handbrake engaged, operator selects AUTO / SmartRTL',
                       'Selecting AUTO or SmartRTL has no effect, the vehicle stays in HOLD.'):
            self.boot()
            self.arm()
            self.drive_out()
            self.select_mode(HOLD)
            self.wait_mode('HOLD', timeout=10)
            self.rc(RC_HANDBRAKE, 1900)
            self.spin(2)
            for mode in (AUTO, SMART_RTL):
                name = MODE_NAMES[mode]
                t0 = self.select_mode(mode)
                self.spin(4)
                t1 = self.t()
                outside = (t1 - t0) - self.time_in_mode(t0, t1, HOLD)
                self.measure('time outside HOLD after selecting %s' % name, outside)
                self.check('%s selected: HOLD again, at most one cycle outside' % name,
                           self.mode() == HOLD and outside <= 2 * TICK + 0.2, self.modes_between(t0, t1))
                self.check_frames('%s selected: no go-home' % name, t0, t1, home=False)
                if mode == SMART_RTL:
                    self.select_mode(HOLD)
                    self.spin(1)

    def T17_ManualHandbrakeToggle(self):
        '''T17: handbrake can be toggled in MANUAL without a mode change'''
        with self.case('T17', 'hb', 'Armed, MANUAL, RC handbrake engaged and released',
                       'In MANUAL the handbrake can be engaged and released, the mode does not change.'):
            self.boot()
            self.arm()
            self.select_mode(MANUAL)
            self.wait_mode('MANUAL', timeout=10)
            self.spin(2)
            t0 = self.t()
            self.rc(RC_HANDBRAKE, 1900)
            self.spin(3)
            t1 = self.t()
            self.check_frames('engaged: hb=1', t0 + 0.7, t1, req=True)
            self.check('engaged: Pi brake engaged (model)', self.pi_brake())
            self.rc(RC_HANDBRAKE, 1000)
            self.spin(3)
            t2 = self.t()
            self.check_frames('released: hb=0', t1 + 0.7, t2, req=False)
            self.check_mode_window('MANUAL throughout', t0, t2, MANUAL)

    def T18_HoldKeepsBrakeAfterSwitchRelease(self):
        '''T18: releasing the RC handbrake in HOLD keeps the brake until a mode change'''
        with self.case('T18', 'hb', 'Armed, HOLD, RC handbrake switch released',
                       'After releasing the switch the brake stays engaged because of HOLD; the vehicle starts only after a mode change.'):
            self.boot()
            self.arm()
            self.select_mode(MANUAL)
            self.wait_mode('MANUAL', timeout=10)
            self.select_mode(HOLD)
            self.wait_mode('HOLD', timeout=10)
            self.rc(RC_HANDBRAKE, 1900)
            self.spin(2)
            t0 = self.t()
            self.rc(RC_HANDBRAKE, 1000)
            self.spin(3)
            t1 = self.t()
            self.check_frames('hb=1 after the switch is released', t0, t1, req=True)
            self.check('Pi brake still engaged (model)', self.pi_brake())
            self.check_mode('still HOLD', HOLD)
            self.select_mode(MANUAL)
            self.wait_mode('MANUAL', timeout=10)
            self.spin(2)
            self.check_last_frame('after selecting MANUAL: hb=0', req=False)

    # ------------------------------------------------------------------
    # Table 6.3: RC loss and failsafe
    # ------------------------------------------------------------------

    def _failsafe_return(self, name, t0, expect_drive=True):
        ts = self.wait_mode_t(SMART_RTL, 8, t0)
        th = self.wait_frame(lambda f: f[2] is True, 8, t0)
        self.measure('%sRC loss -> SmartRTL' % name, self.dt(t0, ts))
        self.measure('%sRC loss -> go_home=1' % name, self.dt(t0, th))
        self.check('%sSmartRTL 2 s after RC loss (1.9 - 3.5 s)' % name, ts is not None and 1.9 <= ts - t0 <= 3.5,
                   'after %s s' % self.dt(t0, ts))
        if th is None:
            self.check('%sgo_home=1 and handbrake released' % name, False, 'no go_home frame')
            return
        self.spin(1)
        self.check_frames('%sgo_home=1 and hb=0 after the start' % name, th, self.t(), req=False, home=True)
        tb = self.wait_until(lambda: not self.pi_brake(), 3)
        self.check('%sPi brake released (model)' % name, tb is not None)
        if expect_drive:
            d0 = self.distance_to_home()
            t_start = self.t()
            t_home = self.wait_until(lambda: self.distance_to_home(use_cached_home=True) < 5, 200)
            d1 = self.distance_to_home()
            self.measure('%sreturn: distance at start' % name, round(d0, 1), 'm')
            self.measure('%sreturn: time to reach home (< 5 m)' % name, self.dt(t_start, t_home))
            self.check('%svehicle returns home under SmartRTL' % name,
                       t_home is not None and self.mode() == SMART_RTL,
                       '%.1f m -> %.1f m, mode %s' % (d0, d1, MODE_NAMES.get(self.mode())))

    def T19_FailsafeReturn(self):
        '''T19: RC loss starts SmartRTL after 2 s and releases the brake'''
        with self.case('T19', 'fs', 'Armed, any mode (MANUAL, HOLD), RC lost (GNSS ok)',
                       'SmartRTL starts after 2 s, the handbrake releases (also when starting from HOLD).'):
            for mode in (MANUAL, HOLD):
                self.boot()
                self.arm()
                self.drive_out()
                self.select_mode(mode)
                self.wait_mode_t(mode, 5)
                self.spin(2)
                t0 = self.rc_lose()
                self._failsafe_return('%s: ' % MODE_NAMES[mode], t0)
                self.stop_pi()

    def T20_FailsafeWithoutGNSS(self):
        '''T20: RC loss without GNSS at arming: HOLD, GPSOK=0'''
        with self.case('T20', 'fs', 'Armed without GNSS, RC lost',
                       'HOLD after 2 s, handbrake stays engaged; GPSOK = 0 on the transmitter already after arming.'):
            self.boot(gps=False)
            self.arm()
            self.spin(2)
            self.check('telemetry GPSOK = 0 after arming', self.telem_value('GPSOK') == 0, self.telem_value('GPSOK'))
            self.select_mode(MANUAL)
            self.wait_mode('MANUAL', timeout=10)
            self.spin(2)
            t0 = self.rc_lose()
            th = self.wait_mode_t(HOLD, 8, t0)
            self.spin(6)
            t1 = self.t()
            self.measure('RC loss -> HOLD', self.dt(t0, th))
            self.check('HOLD after RC loss (1.9 - 3.5 s)', th is not None and 1.9 <= th - t0 <= 3.5,
                       self.modes_between(t0, t1))
            self.check('SmartRTL never active', self.time_in_mode(t0, t1, SMART_RTL) == 0, self.modes_between(t0, t1))
            self.check_frames('no go-home', t0, t1, home=False)
            self.check_frames('hb=1 once in HOLD', th + 0.7 if th else t1, t1, req=True)
            self.check('Pi brake engaged (model)', self.pi_brake())

    def T21_ShortRCLoss(self):
        '''T21: RC loss shorter than 2 s: no return, HOLD on reconnect'''
        with self.case('T21', 'fs', 'Armed, MANUAL, RC lost for less than 2 s',
                       'No return-to-home; when the link returns the vehicle goes to HOLD.'):
            self.boot()
            self.arm()
            self.select_mode(MANUAL)
            self.wait_mode('MANUAL', timeout=10)
            self.spin(2)
            # longer than the RC loss detection time (otherwise the loss is never detected)
            # and shorter than detection + 2 s. A slow parameter set can stretch the
            # outage into a real failsafe; such an attempt is repeated.
            fs = self.rc_fs_timeout()
            upper = fs + 1.4
            for attempt in range(3):
                t0 = self.rc_lose()
                self.spin(fs + 0.6)
                tr = self.rc_restore()
                th = self.wait_mode_t(HOLD, 5, tr)
                self.spin(4)
                t1 = self.t()
                if tr - t0 <= upper:
                    break
                self.note('attempt %u discarded: the outage became %.2f s (parameter set latency)'
                          % (attempt + 1, tr - t0))
                self.select_mode(MANUAL)
                self.wait_mode('MANUAL', timeout=10)
                self.spin(2)
            self.measure('RC outage (SIM_RC_FAIL=1 duration)', tr - t0)
            self.check('outage between %.1f and %.1f s' % (fs, upper), fs < tr - t0 <= upper, '%.2f s' % (tr - t0))
            self.check('no SmartRTL', self.time_in_mode(t0, t1, SMART_RTL) == 0, self.modes_between(t0, t1))
            self.check_frames('no go-home', t0, t1, home=False)
            self.measure('RC restored -> HOLD', self.dt(tr, th))
            self.check('HOLD after the link returns', th is not None and self.mode() == HOLD, self.modes_between(t0, t1))
            self.note('An outage shorter than the RC loss detection time (%.1f s) is not seen as an RC loss at all, '
                      'by ArduRover or by main.lua.' % fs)

    def T22_RCHandbrakeIgnoredOnRCLoss(self):
        '''T22: the RC handbrake switch is ignored once RC is lost'''
        with self.case('T22', 'fs', 'Armed, HOLD, RC handbrake engaged, RC lost (GNSS ok)',
                       'The RC handbrake switch position is ignored: SmartRTL after 2 s, handbrake releases.'):
            self.boot()
            self.arm()
            self.drive_out()
            self.select_mode(HOLD)
            self.wait_mode('HOLD', timeout=10)
            self.rc(RC_HANDBRAKE, 1900)
            self.spin(2)
            t0 = self.rc_lose()
            self._failsafe_return('', t0)

    def T23_PiHandbrakeBlocksFailsafe(self):
        '''T23: joystick active with its handbrake pressed prevents the failsafe return'''
        with self.case('T23', 'fs', 'Armed, HOLD, joystick active with its handbrake pressed, RC lost (GNSS ok)',
                       'The on-board handbrake prevents return-to-home; vehicle waits in HOLD with the brake engaged.',
                       coverage='SITL + Pi model'):
            self.boot()
            self.arm()
            self.drive_out()
            self.select_mode(HOLD)
            self.wait_mode('HOLD', timeout=10)
            self.pi.set(joystick=True, button=True)
            self.spin(3)
            t0 = self.rc_lose()
            self.spin(10)
            t1 = self.t()
            seq = self.modes_between(t0, t1)
            srtl = self.time_in_mode(t0, t1, SMART_RTL)
            self.measure('time in SmartRTL during 10 s', srtl)
            self.check('no SmartRTL lasting more than one cycle', srtl <= 2 * TICK + 0.2, seq)
            self.check_frames('no go-home', t0, t1, home=False)
            self.check_mode('HOLD at the end', HOLD)
            self.check('brake engaged throughout (model)',
                       self.pi_brake() and not [x for x in self.pi.brake_log if x[0] >= t0 and not x[1]])
            if srtl > 0:
                self.note('ArduRover\'s own RC failsafe (FS_ACTION=4) switched to SmartRTL; main.lua put the '
                          'vehicle back to HOLD within one cycle. go_home was never sent.')

    def T24_RCReturnStopsReturn(self):
        '''T24: RC reconnect stops the failsafe return'''
        with self.case('T24', 'fs', 'Armed, SmartRTL (RC lost), RC returns',
                       'Return-to-home stops: HOLD with the handbrake engaged.'):
            self.boot()
            self.arm()
            self.drive_out()
            self.rc_lose()
            if self.wait_mode_t(SMART_RTL, 8) is None:
                raise NotAchievedException("failsafe SmartRTL did not start")
            self.spin(3)
            t0 = self.rc_restore()
            th = self.wait_mode_t(HOLD, 5, t0)
            self.spin(3)
            self.measure('RC restored -> HOLD', self.dt(t0, th))
            self.check('HOLD after RC returns', th is not None and self.mode() == HOLD, self.modes_between(t0, self.t()))
            self.check_last_frame('hb=1, home=0', req=True, home=False)
            self.check('Pi brake engaged (model)', self.wait_until(lambda: self.pi_brake(), 3) is not None)

    # ------------------------------------------------------------------
    # Table 6.4: arming script (RC channel 6)
    # ------------------------------------------------------------------

    def press(self, seconds):
        self.rc(RC_ARM, 1900, wait=False)
        t0 = self.t()
        self.spin(seconds)
        self.rc(RC_ARM, 1000, wait=False)
        return t0

    def arm_time(self, t0, state):
        for (tt, a) in self.arm_log:
            if tt >= t0 and a == state:
                return tt
        return None

    def T25_RCArm(self):
        '''T25: holding RC6 for 1 s arms'''
        with self.case('T25', 'arm', 'Disarmed, RC6 >= 1800 us for at least 1 s',
                       'Vehicle arms, "RC6: armed" message on the GCS.'):
            self.boot()
            t0 = self.press(1.6)
            self.spin(1)
            ta = self.arm_time(t0, True)
            self.measure('press -> armed', self.dt(t0, ta))
            self.check('armed', self.armed())
            self.check('"RC6: armed" message', self.text_seen('RC6: armed', t0))

    def T26_RCShortPress(self):
        '''T26: a press shorter than 1 s does nothing'''
        with self.case('T26', 'arm', 'Disarmed, RC6 >= 1800 us for less than 1 s',
                       'No state change.'):
            self.boot()
            t0 = self.press(0.6)
            self.spin(3)
            self.check('still disarmed', not self.armed())
            self.check('no RC6 message', not self.text_seen('RC6:', t0))

    def T27_RCDisarm(self):
        '''T27: holding RC6 for 1 s disarms and engages the brake'''
        with self.case('T27', 'arm', 'Armed, RC6 >= 1800 us for at least 1 s',
                       'Vehicle disarms, handbrake engages.'):
            self.boot()
            self.arm()
            self.select_mode(MANUAL)
            self.wait_mode('MANUAL', timeout=10)
            self.spin(2)
            self.check_last_frame('before: hb=0 in MANUAL', req=False)
            t0 = self.press(1.6)
            self.spin(2)
            td = self.arm_time(t0, False)
            self.measure('press -> disarmed', self.dt(t0, td))
            self.check('disarmed', not self.armed())
            self.check('"RC6: disarmed" message', self.text_seen('RC6: disarmed', t0))
            self.check_last_frame('hb=1 after disarm', req=True)
            self.check('telemetry HBRK = 1, ARMED = 0',
                       self.telem_value('HBRK') == 1 and self.telem_value('ARMED') == 0,
                       'HBRK=%s ARMED=%s' % (self.telem_value('HBRK'), self.telem_value('ARMED')))
            self.check('Pi brake engaged (model)', self.wait_until(lambda: self.pi_brake(), 3) is not None)

    def T28_RCHeldButton(self):
        '''T28: holding the button toggles only once; reuse needs a 300 ms release'''
        with self.case('T28', 'arm', 'Button held after the toggle',
                       'No second toggle; the button works again only after being released for at least 300 ms.'):
            self.boot()
            # real time: the 0.1 s release must not be stretched by test-side latency
            self.set_parameter('SIM_SPEEDUP', 1)
            t0 = self.press(4.0)
            t_rel = self.t()
            self.spin(0.1)
            # released for only ~0.1 s, then pressed again
            self.rc(RC_ARM, 1900, wait=False)
            t1 = self.t()
            self.measure('short release (measured)', t1 - t_rel)
            armed_during_press = self.armed(cached=True, poll=False)
            toggles = [x for x in self.arm_log if t0 <= x[0] <= t1]
            self.check('one toggle during a 4 s press (armed)', armed_during_press)
            self.check('exactly one arm-state change', len(toggles) == 1, toggles)
            self.spin(1.8)
            self.rc(RC_ARM, 1000, wait=False)
            self.spin(1)
            self.check('re-press after 0.1 s release: no toggle', self.armed())
            # released long enough, then pressed again
            self.spin(0.5)
            t2 = self.press(1.6)
            self.spin(1)
            self.check('re-press after >= 300 ms release: toggles (disarmed)', not self.armed())

    def T29_RCArmFails(self):
        '''T29: failed arming checks are reported'''
        with self.case('T29', 'arm', 'Disarmed, an arming check fails, RC6 held 1 s',
                       'Arming does not happen, "RC6: arm failed" message on the GCS.'):
            self.boot()
            # failing check: Lua checksum mismatch (also covers table 6.6, B5)
            self.set_parameter('SCR_LD_CHECKSUM', 12345)
            self.spin(1)
            t0 = self.press(1.6)
            self.spin(2)
            self.check('still disarmed', not self.armed())
            self.check('"RC6: arm failed" message', self.text_seen('RC6: arm failed', t0))
            self.note('Failing check used: SCR_LD_CHECKSUM set to a wrong value.')

    def T30_RCLostWhilePressed(self):
        '''T30: RC lost while the button is held: no toggle'''
        with self.case('T30', 'arm', 'Button held, RC lost during the press',
                       'No state change.'):
            self.boot()
            self.rc(RC_ARM, 1900, wait=False)
            t0 = self.t()
            self.spin(0.5)
            tl = self.rc_lose()
            self.spin(2.5)
            ta = self.arm_time(t0, True)
            self.measure('press start -> RC lost', tl - t0)
            self.measure('RC lost -> armed', self.dt(tl, ta))
            self.rc(RC_ARM, 1000, wait=False)
            self.spin(0.5)
            self.rc_restore()
            self.spin(3)
            self.check('still disarmed', not self.armed())
            self.check('no RC6 message', not self.text_seen('RC6:', t0))
            self.note('rc:has_valid_input() only turns false when ArduRover declares the RC failsafe, '
                      '%.1f s after the last frame; until then rc:get_pwm(6) returns the last '
                      'value, so a press already held when the link drops reaches the 1 s hold time first.'
                      % self.rc_fs_timeout())

    # ------------------------------------------------------------------
    # Table 6.5: reversing, RC channel 7 (passthrough to the Pi as an actuator command)
    # ------------------------------------------------------------------

    def T31_ReverseManual(self):
        '''T31: the reverse switch reverses the drive in MANUAL'''
        with self.case('T31', 'rev', 'Armed, MANUAL, reverse switch operated',
                       'The lower layer drives backwards while the switch is on and forwards again when it is off.'):
            self.boot()
            # real time: at 10x speed ArduRover 4.6 sends the DroneCAN actuator commands too
            # rarely, so the reverse command reaches the Pi model late (not so at 1x)
            self.set_parameter('SIM_SPEEDUP', 1)
            self.arm()
            self.select_mode(MANUAL)
            self.wait_mode_t(MANUAL, 5)
            self.spin(1)
            self.check('forward before the switch', not self.pi_reverse())
            # SERVO_OUTPUT_RAW at 50 Hz (stream request: 4.6 refuses SET_MESSAGE_INTERVAL for it)
            self.mav.mav.request_data_stream_send(self.sysid_thismav(), 1,
                                                  mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS, 50, 1)

            def servo5():
                m = self.mav.messages.get('SERVO_OUTPUT_RAW')
                return m.servo5_raw if m is not None else None
            t0 = self.reverse_switch(True)
            to = self.wait_until(lambda: (servo5() or 2000) < 1500, 3)
            tr = self.wait_until(self.pi_reverse, 3)
            self.measure('switch on -> SERVO5 output reverse (autopilot)', self.dt(t0, to))
            self.measure('switch on -> Pi reverses', self.dt(t0, tr))
            self.check('Pi reverses within 0.5 s', tr is not None and tr - t0 <= 0.5, 'after %s s' % self.dt(t0, tr))
            self.spin(1)
            t1 = self.reverse_switch(False)
            tf = self.wait_until(lambda: not self.pi_reverse(), 3)
            self.measure('switch off -> Pi forward', self.dt(t1, tf))
            self.check('Pi forward again within 0.5 s', tf is not None and tf - t1 <= 0.5, 'after %s s' % self.dt(t1, tf))
            self.check_mode('stays in MANUAL', MANUAL)

    def T32_ReverseIgnoredInAuto(self):
        '''T32: the reverse switch has no effect in AUTO'''
        with self.case('T32', 'rev', 'Armed, AUTO mission running, reverse switch operated',
                       'Reversing is only used in MANUAL: the lower layer keeps driving forwards.'):
            self.boot()
            # real time: at 10x speed ArduRover 4.6 sends the DroneCAN actuator commands too
            # rarely, so the reverse command reaches the Pi model late (not so at 1x)
            self.set_parameter('SIM_SPEEDUP', 1)
            self.arm()
            # switch operated during the mission
            self.select_mode(AUTO)
            self.wait_mode_t(AUTO, 5)
            self.spin(3)
            t0 = self.reverse_switch(True)
            self.spin(3)
            self.check('switch on during AUTO: Pi keeps driving forwards', not self.reverse_seen(t0),
                       'Pi drove backwards for %s s of %.1f s' % (self.reverse_time(t0), self.t() - t0))
            self.reverse_switch(False)
            self.spin(1)
            # switch left on in MANUAL, then the mission is started
            self.select_mode(MANUAL)
            self.wait_mode_t(MANUAL, 5)
            self.reverse_switch(True)
            self.spin(1)
            t1 = self.select_mode(AUTO)
            ta = self.wait_mode_t(AUTO, 5, t1)
            self.spin(3)
            ta = ta if ta is not None else t1
            self.check('switch left on, AUTO started: Pi drives forwards', not self.reverse_seen(ta + 0.5),
                       'Pi drove backwards for %s s of %.1f s of AUTO' % (self.reverse_time(ta + 0.5), self.t() - ta - 0.5))
            self.reverse_switch(False)
            self.note('RC7 reaches the Pi as an RC passthrough (SERVO3_FUNCTION 57) in every mode; '
                      'the lower layer only discards it while go_home is set, which is never the case in AUTO.')

    def T33_ReverseIgnoredInSmartRTL(self):
        '''T33: the reverse switch has no effect in SmartRTL selected by the operator'''
        with self.case('T33', 'rev', 'Armed, SmartRTL selected by the RC operator, reverse switch operated',
                       'The lower layer discards reversing (go_home) and keeps driving forwards.'):
            self.boot()
            # real time: at 10x speed ArduRover 4.6 sends the DroneCAN actuator commands too
            # rarely, so the reverse command reaches the Pi model late (not so at 1x)
            self.set_parameter('SIM_SPEEDUP', 1)
            self.arm()
            self.drive_out()
            self.select_mode(SMART_RTL)
            self.wait_mode_t(SMART_RTL, 5)
            self.spin(2)
            self.check_last_frame('SmartRTL: go_home=1', home=True)
            t0 = self.reverse_switch(True)
            self.spin(3)
            self.check('Pi keeps driving forwards', not self.reverse_seen(t0),
                       'Pi drove backwards for %s s' % self.reverse_time(t0))
            self.check_mode('stays in SmartRTL', SMART_RTL)
            self.reverse_switch(False)

    def T34_ReverseIgnoredInFailsafe(self):
        '''T34: RC lost while reversing in MANUAL: the failsafe return drives forwards'''
        with self.case('T34', 'rev', 'Armed, MANUAL, reversing, RC lost',
                       'The failsafe return starts and the lower layer discards the held reverse command (go_home).'):
            self.boot()
            # real time: at 10x speed ArduRover 4.6 sends the DroneCAN actuator commands too
            # rarely, so the reverse command reaches the Pi model late (not so at 1x)
            self.set_parameter('SIM_SPEEDUP', 1)
            self.arm()
            self.drive_out()
            self.reverse_switch(True)
            tr = self.wait_until(self.pi_reverse, 3)
            self.check('reversing before the RC loss', tr is not None)
            self.spin(1)
            t0 = self.rc_lose()
            th = self.wait_frame(lambda f: f[2] is True, 8, t0)
            tf = self.wait_until(lambda: not self.pi_reverse(), 8)
            self.spin(4)
            self.measure('RC loss -> go_home=1', self.dt(t0, th))
            self.measure('RC loss -> Pi forward', self.dt(t0, tf))
            cmd = self.pi.reverse_cmd
            self.measure('reverse command during the outage', round(cmd, 2) if cmd is not None else None, '')
            self.check('go_home=1 (failsafe return)', th is not None)
            self.check('Pi forward at the latest when go_home arrives',
                       tf is not None and th is not None and tf <= th + 0.3,
                       'forward %s s after RC loss, go_home after %s s' % (self.dt(t0, tf), self.dt(t0, th)))
            if th is not None:
                self.check('Pi does not reverse during the return', not self.reverse_seen(th + 0.3),
                           'Pi drove backwards for %s s' % self.reverse_time(th + 0.3))
            self.note('ArduRover keeps passing the last RC7 value through while RC is lost '
                      '(command %s), so the held reverse is dropped by the go_home flag, not by the upper layer.'
                      % (round(cmd, 2) if cmd is not None else '?'))
            self.rc(RC_REVERSE, REVERSE_OFF_PWM, wait=False)     # RC is still lost

    def T35_ReverseIgnoredWithJoystick(self):
        '''T35: the RC reverse switch has no effect while the joystick is active'''
        with self.case('T35', 'rev', 'Armed, joystick active, RC reverse switch operated',
                       'The joystick keeps control of the direction; the RC reverse switch is ignored.',
                       coverage='SITL + Pi model (behaviour as specified)'):
            self.boot()
            # real time: at 10x speed ArduRover 4.6 sends the DroneCAN actuator commands too
            # rarely, so the reverse command reaches the Pi model late (not so at 1x)
            self.set_parameter('SIM_SPEEDUP', 1)
            self.arm()
            self.select_mode(MANUAL)
            self.wait_mode_t(MANUAL, 5)
            self.joystick(True)
            self.wait_mode_t(HOLD, 5)
            self.spin(1)
            t0 = self.reverse_switch(True)
            self.spin(2)
            self.check('RC reverse ignored while the joystick is active', not self.reverse_seen(t0),
                       'Pi drove backwards for %s s' % self.reverse_time(t0))
            self.reverse_switch(False)
            self.joystick(False)

    # ------------------------------------------------------------------
    # Table 6.6: safety cases
    # ------------------------------------------------------------------

    def S1_DisarmedJoystick(self):
        '''B1: joystick use while disarmed'''
        with self.case('S1', 'safety', 'Disarmed, joystick used',
                       'The vehicle can be driven with the on-board joystick.',
                       coverage='SITL + Pi model (motor control is Pi-side)'):
            self.boot()
            t0 = self.joystick(True)
            tl = self.wait_until(lambda: self.telem_value('LCTRL') == 1, 3)
            self.spin(3)
            self.check('upper layer reports LCTRL = 1', tl is not None, self.telem_value('LCTRL'))
            self.check('vehicle stays disarmed (upper layer does not interfere)', not self.armed())
            self.check('Pi brake follows the joystick (released, model)', not self.pi_brake())
            self.check_frames('ARDU_STATUS keeps coming, no go-home', t0, self.t(), home=False)
            self.note('Driving with the joystick happens on the Pi; SITL can only show that the upper layer '
                      'does not block it.')

    def S2_CANLoss(self):
        '''B2: CAN link lost'''
        with self.case('S2', 'safety', 'CAN connection lost',
                       'Lower layer brakes after 3 s; upper layer treats joystick and brake flags as stale after 1 s (LCTRL = 0).',
                       coverage='SITL + Pi model'):
            self.boot()
            self.arm()
            self.joystick(True)
            self.wait_mode_t(HOLD, 5)
            self.spin(2)
            t0 = self.t()
            self.pi.set(link_up=False)
            tl = self.wait_until(lambda: self.telem_first_after('LCTRL', t0, 0) is not None, 4)
            tl = self.telem_first_after('LCTRL', t0, 0)
            self.measure('CAN cut -> LCTRL = 0 (upper layer)', self.dt(t0, tl))
            self.check('LCTRL = 0 after about 1 s (<= 1.6 s)', tl is not None and tl - t0 <= 1.6, 'after %s s' % self.dt(t0, tl))
            # the stale joystick no longer forces HOLD
            self.select_mode(MANUAL)
            tm = self.wait_mode_t(MANUAL, 5)
            self.spin(2)
            self.check('stale joystick flag no longer forces HOLD (MANUAL selectable)',
                       tm is not None and self.mode() == MANUAL, self.modes_between(t0, self.t()))
            # lower layer: the joystick is let go while CAN is still down
            self.pi.set(joystick=False)
            tb = self.wait_until(lambda: self.pi_brake(), 6)
            bl = [x for x in self.pi.brake_log if x[0] >= t0 and x[1]]
            if bl:
                self.measure('CAN cut -> Pi brake engaged (model)', bl[0][0] - t0)
            self.check('Pi brake engaged once no ARDU_STATUS for 3 s (model)', tb is not None)
            self.note('The 3 s brake timeout runs on the Pi; here it is the Pi model, applied when the '
                      'joystick is not in use.')

    def S3_AutopilotOff(self):
        '''B3: autopilot switched off'''
        with self.case('S3', 'safety', 'Autopilot module switched off',
                       'Lower layer brakes automatically.', coverage='not testable in SITL'):
            self.note('Needs the real Pi and hardware: from the Pi\'s point of view this is the same as S4 '
                      '(ARDU_STATUS stops), the reaction itself is Pi code.')

    def S4_ScriptStops(self):
        '''B4: Lua script stops'''
        with self.case('S4', 'safety', 'Lua script stops',
                       'Lower layer brakes automatically.', coverage='SITL + Pi model'):
            self.boot()
            self.arm()
            self.select_mode(MANUAL)
            self.wait_mode('MANUAL', timeout=10)
            self.spin(3)
            self.check('Pi brake released before (model)', not self.pi_brake())
            t0 = self.t()
            self.run_cmd(mavutil.mavlink.MAV_CMD_SCRIPTING, p1=mavutil.mavlink.SCRIPTING_CMD_STOP)
            t_ack = self.t()
            self.spin(6)
            last = self.last_frame()
            # a frame already queued when the command was acknowledged may still arrive
            after = self.frames(t_ack + TICK + 0.05)
            self.check('ARDU_STATUS stops when the scripts stop', not after, '%u frames after stop' % len(after))
            bl = [x for x in self.pi.brake_log if x[0] >= t0 and x[1]]
            if bl and last:
                self.measure('last ARDU_STATUS -> Pi brake engaged (model)', bl[0][0] - last[0])
            self.check('Pi brake engaged (model)', self.pi_brake())
            self.note('Scripts stopped with MAV_CMD_SCRIPTING (SCRIPTING_CMD_STOP) instead of editing main.lua.')

    def S5_FaultyScript(self):
        '''B5: faulty or wrong Lua script blocks arming'''
        with self.case('S5', 'safety', 'Lua script not loaded / faulty',
                       'Arming is not allowed.'):
            src = open(os.path.join(SCRIPTS_SRC, 'main.lua')).read()
            broken = src + '\nthis is not lua\n'
            self.boot(main_lua_content=broken, script_ok=False)
            frames = self.frames()
            self.check('faulty main.lua sends no ARDU_STATUS', not frames, '%u frames' % len(frames))
            refused = self.gcs_arm_check_fails()
            self.check('main.lua with a syntax error: arming refused', refused is not None, refused)
            self.stop_pi()
            self.boot()
            self.set_parameter('SCR_RUN_CHECKSUM', 12345)
            refused = self.gcs_arm_check_fails()
            self.check('running-script checksum mismatch: arming refused', refused is not None, refused)
            self.set_parameter('SCR_RUN_CHECKSUM', -1)
            self.spin(1)
            refused = self.gcs_arm_check_fails()
            self.check('correct scripts, checks off: arming allowed (control)', refused is None, refused)
            self.note('With SCR_*_CHECKSUM = -1 a script that fails to load still blocks arming through the '
                      'scripting error pre-arm check (ARMING_CHECK 8192 keeps the SYSTEM check).')

    def S6_PowerLoss(self):
        '''B6: power loss'''
        with self.case('S6', 'safety', 'Power supply lost',
                       'Handbrake engages by design (normally closed).', coverage='not testable in SITL'):
            self.note('Hardware property of the normally-closed brake; nothing to simulate.')

    def _battery_voltage(self):
        '''ArduRover's own battery voltage (BATT_MONITOR) as seen by the GCS, None if missing'''
        m = self.assert_receive_message('SYS_STATUS', timeout=5)
        if m.voltage_battery in (0, 0xFFFF):
            return None
        return m.voltage_battery / 1000.0

    def TEL1_ELRSTelemetry(self):
        '''TEL1: end-to-end ELRS custom telemetry: Pi esc.Status -> ESC telemetry -> Lua -> CRSF passthrough'''
        with self.case('TEL1', 'tel', 'ELRS custom telemetry on the real path',
                       'The transmitter receives the battery voltage and motor temperature sent by the Pi, '
                       'and the handbrake, local control, GPS-ok and armed states of the upper layer.',
                       coverage='SITL + Pi model + ELRS receiver model'):
            for batt_monitor in (8, 9):
                self.boot(elrs_port=self.spare_network_port(),
                          extra_params={'BATT_MONITOR': batt_monitor})
                # real time: the receiver model paces RC frames by the wall clock
                self.set_parameter('SIM_SPEEDUP', 1)
                self.pi.set(battery_v=25.2, motor_temp_c=45.0)
                rx = self.elrs
                try:
                    tag = 'BATT_MONITOR=%u: ' % batt_monitor
                    t_ok = self.wait_until(lambda: rx.value(APPID['BATTMV']) is not None, 60)
                    self.check(tag + 'ELRS receiver detected (device info sent)', rx.device_info_sent > 0,
                               '%u device info replies' % rx.device_info_sent)
                    self.check(tag + 'custom telemetry arrives on the CRSF link', t_ok is not None,
                               'frame types seen: %s' % {hex(k): v for k, v in rx.frames_seen.items()})
                    if batt_monitor == 8:
                        # the telemetry checks are independent of BATT_MONITOR; run them once
                        self.spin(3)
                        mv = rx.value(APPID['BATTMV'])
                        self.check('BATTMV = Pi battery voltage (25.2 V)', mv is not None and abs(mv - 25200) <= 20,
                                   '%s mV' % mv)
                        tc = rx.value(APPID['MOTOR_TEMP'])
                        self.check('motor temperature = Pi value (45 C)', tc is not None and abs(tc - 4500) <= 30,
                                   '%s cdeg' % tc)
                        self.check('disarmed: HBRK = 1, ARMED = 0, LCTRL = 0',
                                   (rx.value(APPID['HBRK']), rx.value(APPID['ARMED']), rx.value(APPID['LCTRL'])) == (1, 0, 0),
                                   'HBRK=%s ARMED=%s LCTRL=%s' % (rx.value(APPID['HBRK']), rx.value(APPID['ARMED']),
                                                                 rx.value(APPID['LCTRL'])))
                        # GPSOK (SmartRTL readiness) needs a settled EKF, which can take a few s after boot
                        tg = self.wait_until(lambda: rx.value(APPID['GPSOK']) == 1, 15)
                        self.measure('telemetry start -> GPSOK = 1 on the transmitter', self.dt(t_ok, tg) if tg else None)
                        self.check('GPSOK = 1 with GNSS', tg is not None, rx.value(APPID['GPSOK']))
                        self.pi.set(battery_v=24.0)
                        t1 = self.t()
                        tv = self.wait_until(lambda: rx.value_after(APPID['BATTMV'], t1) is not None and
                                             abs(rx.value_after(APPID['BATTMV'], t1) - 24000) <= 20, 20)
                        self.check('BATTMV follows a change of the Pi voltage (24.0 V)', tv is not None,
                                   '%s mV' % rx.value(APPID['BATTMV']))
                        self.measure('Pi voltage change -> BATTMV on the transmitter', self.dt(t1, tv))
                        self.arm()
                        self.select_mode(MANUAL)
                        self.wait_mode('MANUAL', timeout=10)
                        t2 = self.t()
                        ta = self.wait_until(lambda: rx.value_after(APPID['ARMED'], t2) == 1 and
                                             rx.value_after(APPID['HBRK'], t2) == 0, 20)
                        self.check('armed, MANUAL: ARMED = 1, HBRK = 0', ta is not None,
                                   'ARMED=%s HBRK=%s' % (rx.value(APPID['ARMED']), rx.value(APPID['HBRK'])))
                        t3 = self.joystick(True)
                        tj = self.wait_until(lambda: rx.value_after(APPID['LCTRL'], t3) == 1, 20)
                        self.check('joystick active: LCTRL = 1', tj is not None, rx.value(APPID['LCTRL']))
                        self.joystick(False)
                        self.disarm_vehicle(force=True)
                    v = self._battery_voltage()
                    crsf_batt = rx.battery_frames[-1][1] if rx.battery_frames else None
                    self.measure(tag + "ArduRover's own battery voltage (GCS)", v if v is not None else 'missing', 'V' if v else '')
                    self.measure(tag + 'standard CRSF battery frame', crsf_batt if crsf_batt is not None else 'not sent',
                                 'V' if crsf_batt is not None else '')
                    self.note(tag + "ArduRover's own battery reading: %s" % (('%.2f V' % v) if v is not None else 'missing'))
                finally:
                    self.set_parameter('SIM_SPEEDUP', self.default_speedup())
                    self.stop_pi()

    def tests(self):
        return [
            self.T01_DisarmedHandbrake,
            self.T02_DisarmedRCLoss,
            self.T03_JoystickForcesHold,
            self.T04_JoystickBlocksRCModeChange,
            self.T05_JoystickOwnsHandbrake,
            self.T06_HoldAfterJoystickRelease,
            self.T07_JoystickBlocksFailsafe,
            self.T08_FailsafeAfterJoystickRelease,
            self.T09_JoystickDuringReturn,
            self.T10_RCReturnJoystickKeepsControl,
            self.T11_EarlierJoystickHoldDoesNotBlockFailsafe,
            self.T12_HoldRequestsBrake,
            self.T13_LeavingHoldReleasesBrake,
            self.T14_RCHandbrakeForcesHold,
            self.T15_PiHandbrakeForcesHold,
            self.T16_HandbrakeBlocksAutoModes,
            self.T17_ManualHandbrakeToggle,
            self.T18_HoldKeepsBrakeAfterSwitchRelease,
            self.T19_FailsafeReturn,
            self.T20_FailsafeWithoutGNSS,
            self.T21_ShortRCLoss,
            self.T22_RCHandbrakeIgnoredOnRCLoss,
            self.T23_PiHandbrakeBlocksFailsafe,
            self.T24_RCReturnStopsReturn,
            self.T25_RCArm,
            self.T26_RCShortPress,
            self.T27_RCDisarm,
            self.T28_RCHeldButton,
            self.T29_RCArmFails,
            self.T30_RCLostWhilePressed,
            self.T31_ReverseManual,
            self.T32_ReverseIgnoredInAuto,
            self.T33_ReverseIgnoredInSmartRTL,
            self.T34_ReverseIgnoredInFailsafe,
            self.T35_ReverseIgnoredWithJoystick,
            self.S1_DisarmedJoystick,
            self.S2_CANLoss,
            self.S3_AutopilotOff,
            self.S4_ScriptStops,
            self.S5_FaultyScript,
            self.S6_PowerLoss,
            self.TEL1_ELRSTelemetry,
        ]
