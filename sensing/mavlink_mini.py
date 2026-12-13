"""Minimal zero-dependency MAVLink v1/v2 wire codec & TCP client for Ironlark.

Replaces ~95 MiB of auto-generated pymavlink/lxml XML dialect tables with ~200 lines of
stdlib struct + socket covering the exact 17 ArduPilot messages Ironlark uses.
"""

import select
import socket
import struct
import time

# MAVLink protocol constants (ArduPilot common/ardupilotmega dialect)
MAV_TYPE_GCS = 6
MAV_AUTOPILOT_INVALID = 8
MAV_MODE_FLAG_SAFETY_ARMED = 128
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
MAV_RESULT_ACCEPTED = 0
MAV_DATA_STREAM_ALL = 0
MAV_FRAME_LOCAL_NED = 1
MAV_PARAM_TYPE_INT8 = 2

MAV_CMD_NAV_TAKEOFF = 22
MAV_CMD_DO_SET_MODE = 176
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_CMD_SET_MESSAGE_INTERVAL = 511

MAVLINK_MSG_ID_LOCAL_POSITION_NED = 32
MAVLINK_MSG_ID_POSITION_TARGET_LOCAL_NED = 85

# Exact wire layouts: msgid -> (name, crc_extra, struct_fmt, field_names, string_fields)
_SPECS = {
    0: (
        "HEARTBEAT",
        50,
        "<IBBBBB",
        ("custom_mode", "type", "autopilot", "base_mode", "system_status", "mavlink_version"),
        (),
    ),
    2: ("SYSTEM_TIME", 137, "<QI", ("time_unix_usec", "time_boot_ms"), ()),
    20: (
        "PARAM_REQUEST_READ",
        214,
        "<hBB16s",
        ("param_index", "target_system", "target_component", "param_id"),
        ("param_id",),
    ),
    22: (
        "PARAM_VALUE",
        220,
        "<fHH16sB",
        ("param_value", "param_count", "param_index", "param_id", "param_type"),
        ("param_id",),
    ),
    23: (
        "PARAM_SET",
        168,
        "<fBB16sB",
        ("param_value", "target_system", "target_component", "param_id", "param_type"),
        ("param_id",),
    ),
    24: (
        "GPS_RAW_INT",
        24,
        "<QiiiHHHHBBiIIIIH",
        (
            "time_usec",
            "lat",
            "lon",
            "alt",
            "eph",
            "epv",
            "vel",
            "cog",
            "fix_type",
            "satellites_visible",
            "alt_ellipsoid",
            "h_acc",
            "v_acc",
            "vel_acc",
            "hdg_acc",
            "yaw",
        ),
        (),
    ),
    30: (
        "ATTITUDE",
        39,
        "<Iffffff",
        ("time_boot_ms", "roll", "pitch", "yaw", "rollspeed", "pitchspeed", "yawspeed"),
        (),
    ),
    32: ("LOCAL_POSITION_NED", 185, "<Iffffff", ("time_boot_ms", "x", "y", "z", "vx", "vy", "vz"), ()),
    33: (
        "GLOBAL_POSITION_INT",
        104,
        "<IiiiihhhH",
        ("time_boot_ms", "lat", "lon", "alt", "relative_alt", "vx", "vy", "vz", "hdg"),
        (),
    ),
    66: (
        "REQUEST_DATA_STREAM",
        148,
        "<HBBBB",
        ("req_message_rate", "target_system", "target_component", "req_stream_id", "start_stop"),
        (),
    ),
    76: (
        "COMMAND_LONG",
        152,
        "<fffffffHBBB",
        (
            "param1",
            "param2",
            "param3",
            "param4",
            "param5",
            "param6",
            "param7",
            "command",
            "target_system",
            "target_component",
            "confirmation",
        ),
        (),
    ),
    77: (
        "COMMAND_ACK",
        143,
        "<HBBiBB",
        ("command", "result", "progress", "result_param2", "target_system", "target_component"),
        (),
    ),
    84: (
        "SET_POSITION_TARGET_LOCAL_NED",
        143,
        "<IfffffffffffHBBB",
        (
            "time_boot_ms",
            "x",
            "y",
            "z",
            "vx",
            "vy",
            "vz",
            "afx",
            "afy",
            "afz",
            "yaw",
            "yaw_rate",
            "type_mask",
            "target_system",
            "target_component",
            "coordinate_frame",
        ),
        (),
    ),
    85: (
        "POSITION_TARGET_LOCAL_NED",
        140,
        "<IfffffffffffHB",
        (
            "time_boot_ms",
            "x",
            "y",
            "z",
            "vx",
            "vy",
            "vz",
            "afx",
            "afy",
            "afz",
            "yaw",
            "yaw_rate",
            "type_mask",
            "coordinate_frame",
        ),
        (),
    ),
    102: ("VISION_POSITION_ESTIMATE", 158, "<Qffffff", ("usec", "x", "y", "z", "roll", "pitch", "yaw"), ()),
    193: (
        "EKF_STATUS_REPORT",
        71,
        "<fffffHf",
        (
            "velocity_variance",
            "pos_horiz_variance",
            "pos_vert_variance",
            "compass_variance",
            "terrain_alt_variance",
            "flags",
            "airspeed_variance",
        ),
        (),
    ),
    253: ("STATUSTEXT", 83, "<B50sHB", ("severity", "text", "id", "chunk_seq"), ("text",)),
}

_COMPILED = {
    msgid: (name, crc, struct.Struct(fmt), fields, set(sfields))
    for msgid, (name, crc, fmt, fields, sfields) in _SPECS.items()
}


def _crc16_x25(data, crc_extra):
    crc = 0xFFFF
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    tmp = crc_extra ^ (crc & 0xFF)
    tmp ^= (tmp << 4) & 0xFF
    return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF


class MavMessage:
    __slots__ = ("_type", "_src_sys", "_src_comp", "_fields")

    def __init__(self, msg_type, src_sys, src_comp, fields):
        self._type = msg_type
        self._src_sys = src_sys
        self._src_comp = src_comp
        self._fields = fields

    def get_type(self):
        return self._type

    def get_srcSystem(self):
        return self._src_sys

    def get_srcComponent(self):
        return self._src_comp

    def __getattr__(self, name):
        try:
            return self._fields[name]
        except KeyError as exc:
            raise AttributeError(name) from exc

    def to_dict(self):
        d = {"mavpackettype": self._type}
        d.update(self._fields)
        return d


class MavSender:
    """Drop-in subset of pymavlink's conn.mav encoder methods (MAVLink v1)."""

    def __init__(self, sock, src_sys=255, src_comp=0):
        self._sock = sock
        self._src_sys = src_sys
        self._src_comp = src_comp
        self._seq = 0

    def _send(self, msgid, payload):
        _, crc_extra, _, _, _ = _COMPILED[msgid]
        hdr = struct.pack("<BBBBBB", 0xFE, len(payload), self._seq, self._src_sys, self._src_comp, msgid)
        self._seq = (self._seq + 1) & 0xFF
        crc = _crc16_x25(hdr[1:] + payload, crc_extra)
        self._sock.sendall(hdr + payload + struct.pack("<H", crc))

    def heartbeat_send(self, type_, autopilot, base_mode, custom_mode, system_status, mavlink_version=3):
        self._send(0, _COMPILED[0][2].pack(custom_mode, type_, autopilot, base_mode, system_status, mavlink_version))

    def request_data_stream_send(self, target_sys, target_comp, req_stream_id, req_message_rate, start_stop):
        self._send(66, _COMPILED[66][2].pack(req_message_rate, target_sys, target_comp, req_stream_id, start_stop))

    def param_request_read_send(self, target_sys, target_comp, param_id, param_index):
        raw = param_id if isinstance(param_id, bytes) else param_id.encode("ascii")
        self._send(20, _COMPILED[20][2].pack(param_index, target_sys, target_comp, raw[:16].ljust(16, b"\x00")))

    def param_set_send(self, target_sys, target_comp, param_id, param_value, param_type):
        raw = param_id if isinstance(param_id, bytes) else param_id.encode("ascii")
        self._send(
            23,
            _COMPILED[23][2].pack(float(param_value), target_sys, target_comp, raw[:16].ljust(16, b"\x00"), param_type),
        )

    def command_long_send(self, target_sys, target_comp, command, confirmation, p1, p2, p3, p4, p5, p6, p7):
        self._send(
            76,
            _COMPILED[76][2].pack(
                float(p1),
                float(p2),
                float(p3),
                float(p4),
                float(p5),
                float(p6),
                float(p7),
                int(command),
                int(target_sys),
                int(target_comp),
                int(confirmation),
            ),
        )

    def vision_position_estimate_send(self, usec, x, y, z, roll, pitch, yaw):
        self._send(
            102,
            _COMPILED[102][2].pack(
                int(usec),
                float(x),
                float(y),
                float(z),
                float(roll),
                float(pitch),
                float(yaw),
            ),
        )

    def set_position_target_local_ned_send(
        self,
        time_boot_ms,
        target_sys,
        target_comp,
        coordinate_frame,
        type_mask,
        x,
        y,
        z,
        vx,
        vy,
        vz,
        afx,
        afy,
        afz,
        yaw,
        yaw_rate,
    ):
        self._send(
            84,
            _COMPILED[84][2].pack(
                int(time_boot_ms),
                float(x),
                float(y),
                float(z),
                float(vx),
                float(vy),
                float(vz),
                float(afx),
                float(afy),
                float(afz),
                float(yaw),
                float(yaw_rate),
                int(type_mask),
                int(target_sys),
                int(target_comp),
                int(coordinate_frame),
            ),
        )


class MavTcpConnection:
    """Drop-in TCP MAVLink v1/v2 connection (tcp:host:port) with zero external deps."""

    def __init__(self, endpoint, source_system=255, source_component=0):
        if not endpoint.startswith("tcp:"):
            raise ValueError(f"Unsupported MAVLink endpoint: {endpoint}")
        _, host, port_s = endpoint.split(":")
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(2.0)
        sock.connect((host, int(port_s)))
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.setblocking(False)
        self._sock = sock
        self._buf = bytearray()
        self.target_system = 1
        self.target_component = 1
        self.mav = MavSender(sock, src_sys=source_system, src_comp=source_component)

    def _parse_one(self):
        buf = self._buf
        while buf:
            stx = buf[0]
            if stx == 0xFE:  # MAVLink v1
                if len(buf) < 8:
                    return None
                plen = buf[1]
                total = 8 + plen
                if len(buf) < total:
                    return None
                src_sys, src_comp, msgid = buf[3], buf[4], buf[5]
                payload = bytes(buf[6 : 6 + plen])
                wire_crc = buf[6 + plen] | (buf[7 + plen] << 8)
                spec = _COMPILED.get(msgid)
                if spec is not None:
                    name, crc_extra, st, fields, sfields = spec
                    if _crc16_x25(buf[1 : 6 + plen], crc_extra) != wire_crc:
                        del buf[0]
                        continue
                    del buf[:total]
                    return self._decode(name, src_sys, src_comp, st, fields, sfields, payload)
                del buf[:total]
            elif stx == 0xFD:  # MAVLink v2
                if len(buf) < 12:
                    return None
                plen = buf[1]
                incompat = buf[2]
                sig_len = 13 if (incompat & 0x01) else 0
                total = 12 + plen + sig_len
                if len(buf) < total:
                    return None
                src_sys, src_comp = buf[5], buf[6]
                msgid = buf[7] | (buf[8] << 8) | (buf[9] << 16)
                payload = bytes(buf[10 : 10 + plen])
                wire_crc = buf[10 + plen] | (buf[11 + plen] << 8)
                spec = _COMPILED.get(msgid)
                if spec is not None:
                    name, crc_extra, st, fields, sfields = spec
                    if _crc16_x25(buf[1 : 10 + plen], crc_extra) != wire_crc:
                        del buf[0]
                        continue
                    del buf[:total]
                    return self._decode(name, src_sys, src_comp, st, fields, sfields, payload)
                del buf[:total]
            else:
                # Resync to next STX byte
                i1 = buf.find(b"\xfe")
                i2 = buf.find(b"\xfd")
                if i1 < 0 and i2 < 0:
                    buf.clear()
                    return None
                idx = min(i for i in (i1, i2) if i >= 0)
                del buf[:idx]
        return None

    @staticmethod
    def _decode(name, src_sys, src_comp, st, fields, sfields, payload):
        if len(payload) < st.size:
            payload = payload + b"\x00" * (st.size - len(payload))
        vals = st.unpack_from(payload, 0)
        fmap = {}
        for k, v in zip(fields, vals):
            if k in sfields:
                fmap[k] = v.split(b"\x00", 1)[0].decode("ascii", errors="replace")
            else:
                fmap[k] = v
        return MavMessage(name, src_sys, src_comp, fmap)

    def _fill(self, timeout):
        if timeout is None or timeout > 0:
            r, _, _ = select.select([self._sock], [], [], timeout)
            if not r:
                return False
        try:
            chunk = self._sock.recv(16384)
        except BlockingIOError:
            return False
        if not chunk:
            raise EOFError("MAVLink TCP connection closed")
        self._buf.extend(chunk)
        return True

    def recv_match(self, blocking=False, timeout=None):
        msg = self._parse_one()
        if msg is not None:
            return msg
        if not blocking:
            self._fill(0.0)
            return self._parse_one()
        deadline = None if timeout is None else (time.monotonic() + timeout)
        while True:
            rem = None if deadline is None else max(0.0, deadline - time.monotonic())
            if rem is not None and rem <= 0.0:
                self._fill(0.0)
                return self._parse_one()
            if not self._fill(rem):
                return None
            msg = self._parse_one()
            if msg is not None:
                return msg

    def close(self):
        try:
            self._sock.close()
        except OSError:
            pass


def mavlink_connection(endpoint, source_system=255, retries=0):
    del retries
    return MavTcpConnection(endpoint, source_system=source_system)
