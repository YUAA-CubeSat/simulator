from __future__ import annotations

import math
import subprocess
import os
import select
import time
import secrets

import numpy as np
import serial

from . import protocol as wire


def validate_command(dipole, length):
    dipole = np.asarray(dipole, dtype=float)
    if dipole.shape != (3,) or not np.all(np.isfinite(dipole)):
        raise ValueError("dipole must be a finite 3-vector")
    length = float(length)
    if not np.isfinite(length):
        raise ValueError("boom target must be finite")
    return dipole, length


class _BinaryController:
    require_actuator_stream = True

    def _configure_exchange(self, config, default):
        self.exchange = config.get("exchange", default)
        if self.exchange not in ("autonomous", "lockstep"):
            raise ValueError("exchange must be autonomous or lockstep")
        self.sync_period = float(config.get("sync_period_s", 1.0))
        if not math.isfinite(self.sync_period) or self.sync_period <= 0:
            raise ValueError("sync_period_s must be positive and finite")
        self.sync_token = secrets.randbits(32)
        self.syncs = {}
        self.next_sync = None
        self.stream_started = None
        self.last_stream_rx = None
        self.last_stream_sequence = None
        self.stream_command = (np.zeros(3), 0.0)
        self.stream_estimate = None
        self.rx_frame_errors = 0
        self.rx_discard = False
        self.last_sync_tx = None
        self.stream_rejects = dict(anchor=0, timestamp=0, sequence=0)
        self.bytes_since_command = 0

    @staticmethod
    def _delta32(new, old):
        return ((new - old + 0x80000000) & 0xffffffff) - 0x80000000

    def _stream_step(self, tick, time_s, dt_s, *, watchdog=True):
        now = time.monotonic()
        if self.stream_started is None:
            self.stream_started = now
        period = wire.quantize(dt_s, 1000)
        if not 1 <= period <= 65535:
            raise ValueError("control period must be 1..65535 ms")
        # Retry a lost anchor during a gap, without extending the watchdog.
        retry = (self.transport == 'UART' and self.last_stream_rx is not None
                 and self.last_sync_tx is not None
                 and now - max(self.last_stream_rx, self.last_sync_tx) >= self.timeout / 3)
        if self.next_sync is None or now >= self.next_sync or retry:
            self.last_sync_tx = now
            self.sync_token = (self.sync_token + 1) & 0xffffffff
            host_ms = wire.quantize(time_s, 1000) & 0xffffffff
            self.pending.extend(wire.encode(wire.T, [self.sync_token, host_ms, period]))
            self.syncs[self.sync_token] = (host_ms, time_s, now)
            while len(self.syncs) > 16:
                del self.syncs[next(iter(self.syncs))]
            self.next_sync = now + (self.sync_period if self.last_stream_rx is not None else min(self.sync_period, self.timeout / 3))
        if self.pending:
            self._send(bytes(self.pending))
            self.pending.clear()
        # Nonblocking and bounded: no request/reply round trip on the physics path.
        data = self._read_available()
        self.bytes_since_command += len(data)
        if data and self.on_receive is not None:
            self.on_receive(data)
        for kind, values in self._frames(data):
            if kind in (wire.N, wire.K):
                continue  # Antenna status never renews the actuator watchdog.
            if kind != wire.U:
                raise ValueError("autonomous exchange requires U actuator frames; check firmware clock mode")
            seq, mx, my, mz, boom, epoch, valid, wx, wy, wz, local_ms, sync_tick, host_ms, sync_local, synced = values
            if synced not in (0, 1) or valid not in (0, 1) or (not valid and any((wx, wy, wz))):
                self.rx_frame_errors += 1
                continue
            anchor = self.syncs.get(sync_tick)
            if not synced or anchor is None or anchor[0] != host_ms:
                self.stream_rejects['anchor'] += 1
                continue  # Startup/previous-session stream is not an acknowledgement of our anchor.
            delta = self._delta32(local_ms, sync_local)
            if delta < 0:
                self.stream_rejects['timestamp'] += 1
                continue
            # Map firmware time to the host's monotonic clock using the echoed anchor.
            # This bounds buffered command age; anchor transit time is conservatively included.
            age = time.monotonic() - (anchor[2] + delta / 1000)
            if age > self.timeout or age < -self.timeout:
                self.stream_rejects['timestamp'] += 1
                continue
            if self.last_stream_sequence is not None and self._delta32(seq, self.last_stream_sequence) <= 0:
                self.stream_rejects['sequence'] += 1
                continue
            self.bytes_since_command = 0
            for key in self.stream_rejects:
                self.stream_rejects[key] = 0
            self.last_stream_sequence = seq
            self.last_stream_rx = time.monotonic() - max(0.0, age)
            self.stream_command = validate_command([mx/1e6, my/1e6, mz/1e6], boom/1000)
            rate_time = anchor[1] + self._delta32(epoch, sync_local) / 1000
            self.stream_estimate = (rate_time, valid, wx/1e6, wy/1e6, wz/1e6)
        last = self.stream_started if self.last_stream_rx is None else self.last_stream_rx
        expired = time.monotonic() - last > self.timeout
        if not self.require_actuator_stream and (self.last_stream_rx is None or expired):
            # No U during SAFE. Keep the sequence and anchors for replay checks,
            # but discard both the old target and the old rate estimate.
            self.stream_command = (np.zeros(3), None)
            self.stream_estimate = self.estimate = None
            return self.stream_command
        if watchdog and expired:
            raise TimeoutError(f"{self.transport} actuator stream timed out "
                               f"(tick={tick}, partial_reply_bytes={len(self.buffer)}, "
                               f"invalid_frames={self.rx_frame_errors}, timeout_s={self.timeout:g}, "
                               f"last_sequence={self.last_stream_sequence}, "
                               f"bytes_since_command={self.bytes_since_command}, "
                               f"rejected_since_command={self.stream_rejects})")
        self.estimate = self.stream_estimate
        return self.stream_command

    def _frames(self, data):
        """Bounded, resynchronizing parser shared by startup and streaming."""
        for byte in data:
            if byte:
                if not self.rx_discard:
                    self.buffer.append(byte)
                    if len(self.buffer) > wire.MAX_FRAME:
                        self.buffer.clear(); self.rx_discard = True
                        self.rx_frame_errors += 1
                continue
            if self.rx_discard:
                self.rx_discard = False
                continue
            if not self.buffer:
                continue
            packet = bytes(self.buffer); self.buffer.clear()
            try:
                decoded = wire.decode(packet)
            except ValueError:
                self.rx_frame_errors += 1
                continue
            yield decoded

    def _send(self, data):
        deadline = time.monotonic() + self.timeout
        offset = 0
        while offset < len(data):
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f"{self.transport} write timed out")
            # Use a stable initial timeout. Only partial writes need the
            # shrinking remainder. pySerial setters reconfigure the UART.
            written = self._write(data[offset:], remaining if offset else self.timeout)
            if not written:
                raise ConnectionError(f"{self.transport} closed during write")
            offset += written

    def _sensor(self, kind, values):
        # Batch the current cycle into one host write, reducing USB transactions.
        values[0] &= 0xffffffff  # Millisecond timestamps wrap consistently with firmware.
        frame = wire.encode(kind, values)
        if len(self.pending) + len(frame) > 4096:
            raise ValueError("sensor batch exceeds 4096 bytes; issue a control step")
        self.pending.extend(frame)

    def magnetometers(self, time_s, *readings):
        for sensor_id, reading in enumerate(readings):
            self._sensor(wire.M, [wire.quantize(time_s, 1000), sensor_id,
                                 *(wire.quantize(x, 1e9) for x in reading)])

    def accelerometers(self, time_s, *readings):
        for sensor_id, reading in enumerate(readings):
            self._sensor(wire.C, [wire.quantize(time_s, 1000), sensor_id,
                                 *(wire.quantize(x, 1e6) for x in reading)])

    def gyroscopes(self, time_s, *readings):
        for sensor_id, reading in enumerate(readings):
            self._sensor(wire.G, [wire.quantize(time_s, 1000), sensor_id,
                                  *(wire.quantize(x, 1e6) for x in reading)])

    def gyroscope(self, time_s, reading):
        """Legacy single-gyro callback, retained for existing clients."""
        self._sensor(wire.G, [wire.quantize(time_s, 1000), *(wire.quantize(x, 1e6) for x in reading)])

    def sun(self, time_s, vector):
        values = [wire.quantize(x, 32767) for x in vector] if vector is not None else [0, 0, 0]
        self._sensor(wire.S, [wire.quantize(time_s, 1000), int(vector is not None), *values])

    def battery(self, time_s, voltage_V, power_W):
        if not 3.2 <= voltage_V <= 4.2:
            raise ValueError("battery voltage must be in [3.2, 4.2] V")
        self._sensor(wire.B, [wire.quantize(time_s, 1000), wire.quantize(voltage_V, 1000), wire.quantize(power_W, 1000)])

    def step(self, tick, time_s, dt_s):
        if self.exchange == "autonomous":
            return self._stream_step(tick, time_s, dt_s)
        self.estimate = None
        period = wire.quantize(dt_s, 1000)
        if period <= 0:
            raise ValueError("control period must round to at least 1 ms")
        request = wire.encode(wire.T, [tick & 0xffffffff, wire.quantize(time_s, 1000) & 0xffffffff, period])
        self._send(bytes(self.pending) + request)
        self.pending.clear()
        deadline = time.monotonic() + self.timeout
        while True:
            if 0 in self.buffer:
                packet, _, rest = self.buffer.partition(b"\0")
                self.buffer = bytearray(rest)
                if not packet:
                    continue
                kind, values = wire.decode(packet)
                if kind in (wire.N, wire.K):
                    continue
                if kind != wire.A or values[0] != (tick & 0xffffffff):
                    raise ValueError("invalid actuator message or tick mismatch")
                _, mx, my, mz, boom, epoch, valid, wx, wy, wz = values
                if valid not in (0, 1) or (not valid and any((wx, wy, wz))):
                    raise ValueError("invalid estimate telemetry")
                self.estimate = (epoch / 1000, valid, wx / 1e6, wy / 1e6, wz / 1e6)
                return validate_command([mx / 1e6, my / 1e6, mz / 1e6], boom / 1000)
            if len(self.buffer) > wire.MAX_FRAME:
                raise ValueError("oversized binary actuator frame")
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise self._actuator_timeout(tick)
            try:
                data = self._read(remaining)
            except TimeoutError as exc:
                raise self._actuator_timeout(tick) from exc
            if not data:
                raise ConnectionError(f"{self.transport} closed")
            if self.on_receive is not None:
                self.on_receive(data)
            self.buffer.extend(data)

    def _actuator_timeout(self, tick):
        port = getattr(self, "port_name", None)
        endpoint = f", port={port}" if port is not None else ""
        return TimeoutError(
            f"{self.transport} actuator command timed out "
            f"(tick={tick}{endpoint}, partial_reply_bytes={len(self.buffer)}, "
            f"timeout_s={self.timeout:g})")


class SitlController(_BinaryController):
    transport = "SITL"

    def __init__(self, config, on_receive=None):
        self._configure_exchange(config, "lockstep")
        self.timeout = float(config["timeout_s"])
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("SITL timeout_s must be positive and finite")
        startup_delay = float(config.get("startup_delay_s", 0))
        if not math.isfinite(startup_delay) or startup_delay < 0:
            raise ValueError("SITL startup_delay_s must be nonnegative and finite")
        command = config.get("command")
        if not isinstance(command, list) or not command or any(not isinstance(arg, str) or not arg for arg in command):
            raise ValueError("sitl.command must be a nonempty list of strings")
        self.on_receive = on_receive
        self.buffer = bytearray()
        self.pending = bytearray()
        self.process = subprocess.Popen(command, cwd=config.get("cwd"), stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, bufsize=0)
        try:
            self.write_fd = self.process.stdin.fileno()
            self.read_fd = self.process.stdout.fileno()
            os.set_blocking(self.write_fd, False)
            os.set_blocking(self.read_fd, False)
            if startup_delay:
                try:
                    status = self.process.wait(timeout=startup_delay)
                except subprocess.TimeoutExpired:
                    pass  # Boot grace period elapsed; begin protocol traffic.
                else:
                    raise ConnectionError(f"SITL process exited during startup with status {status}")
        except BaseException:
            self.close()
            raise

    def _write(self, data, remaining):
        if not select.select([], [self.write_fd], [], remaining)[1]:
            raise TimeoutError("SITL write timed out")
        return os.write(self.write_fd, data)

    def _read(self, remaining):
        if not select.select([self.read_fd], [], [], remaining)[0]:
            raise TimeoutError("SITL actuator command timed out")
        return os.read(self.read_fd, 256)

    def _read_available(self):
        if not select.select([self.read_fd], [], [], 0)[0]:
            return b""
        data = os.read(self.read_fd, 4096)
        if not data:
            raise ConnectionError("SITL closed")
        return data

    def close(self):
        # EOF lets cooperative controllers exit; terminate/kill bound cleanup time.
        self.process.stdin.close()
        try:
            self.process.wait(timeout=0.5)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        finally:
            self.process.stdout.close()


class HitlController(_BinaryController):
    transport = "UART"

    def __init__(self, config, on_receive=None):
        self._configure_exchange(config, "autonomous")
        self.require_actuator_stream = config.get("require_actuator_stream", False)
        if type(self.require_actuator_stream) is not bool:
            raise ValueError("hitl.require_actuator_stream must be a boolean")
        self.on_receive = on_receive
        baud = int(config["baudrate"])
        if baud <= 0:
            raise ValueError("HITL baudrate must be positive")
        self.timeout = float(config["timeout_s"])
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("HITL timeout_s must be positive and finite")
        startup_delay = float(config.get("startup_delay_s", 0))
        if not math.isfinite(startup_delay) or startup_delay < 0:
            raise ValueError("HITL startup_delay_s must be nonnegative and finite")
        self.port_name = config["port"]
        self.serial = serial.Serial(
            port=self.port_name, baudrate=baud,
            bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE, timeout=self.timeout,
            write_timeout=self.timeout, xonxoff=False, rtscts=False, dsrdtr=False)
        try:
            # Opening a serial adapter may reset the board; UART initialization
            # runs later in the OBC services task. Do not send T during boot.
            if startup_delay:
                time.sleep(startup_delay)
            self.serial.reset_input_buffer()
        except BaseException:
            self.serial.close()
            raise
        self.buffer = bytearray()
        self.pending = bytearray()

    def reset_platform(self):
        """Start a new HITL session; reject stale acknowledgements and telemetry."""
        token = secrets.randbits(32)
        request = b"\0" + wire.encode(wire.R, [token])
        deadline = time.monotonic() + 5.0
        next_request = 0.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_request:
                self._send(request)
                next_request = now + 0.25
            try:
                data = self._read(min(0.25, max(0.001, deadline - time.monotonic())))
            except TimeoutError:
                continue
            if self.on_receive is not None:
                self.on_receive(data)
            for kind, values in self._frames(data):
                if kind == wire.K and values == [token]:
                    self.buffer.clear()
                    self.rx_discard = False
                    self.pending.clear()
                    self.syncs.clear()
                    self.next_sync = None
                    self.stream_started = self.last_stream_rx = None
                    self.last_stream_sequence = None
                    self.stream_command = (np.zeros(3), 0.0)
                    self.stream_estimate = None
                    return
        raise TimeoutError("HITL reset was not acknowledged within 5 s; check the "
                           "port/baudrate and flash hitl-platform firmware with reset support")

    def wait_for_antenna_deployment(self):
        """Wait without a deadline for all four normal-mode doors to open.

        No physics, T anchors or actuator watchdog runs during this phase.
        Connect before deployment: status changes are not replayed.
        Ctrl-C and transport failures still propagate normally.
        """
        while True:
            try:
                data = self._read(0.25)
            except TimeoutError:
                continue
            if self.on_receive is not None:
                self.on_receive(data)
            deployed = False
            for kind, values in self._frames(data):
                if kind == wire.N:
                    _, status, heaters, elapsed, switches = values
                    deployed |= (status == 0xf0 and heaters == 0 and switches == 0xff)
            if deployed:
                # Drop pre-start actuator fragments; only our new T anchors count.
                self.buffer.clear()
                self.rx_discard = False
                self.stream_started = None
                self.last_stream_rx = None
                self.last_stream_sequence = None
                self.next_sync = None
                self.syncs.clear()
                return

    def wait_for_actuator_stream(self, dt_s, publish_sensors):
        """Finish autonomous startup without advancing physics or timing out.

        Deployment precedes OBC service initialization. Supply the frozen initial
        sensor state and T anchors until a fresh, synchronized U confirms readiness.
        Only this startup path disables the missing-actuator watchdog; I/O errors
        and write deadlines still propagate. Lockstep has no unsolicited stream.
        """
        if self.exchange != "autonomous":
            return
        while True:
            publish_sensors()
            self._stream_step(0, 0.0, dt_s, watchdog=False)
            if self.last_stream_rx is not None:
                # Refresh the anchor against the newly starting simulation clock.
                self.next_sync = None
                return
            time.sleep(dt_s)

    def _write(self, data, remaining):
        try:
            if self.serial.write_timeout != remaining:
                self.serial.write_timeout = remaining
            return self.serial.write(data)
        except serial.SerialTimeoutException as exc:
            raise TimeoutError("UART write timed out") from exc
        except serial.SerialException as exc:
            raise ConnectionError(f"UART write failed: {exc}") from exc

    def _read(self, remaining):
        try:
            if self.serial.timeout != remaining:
                self.serial.timeout = remaining
            # Wait for one byte when idle; drain available bytes without waiting
            # to fill a 256-byte buffer on every short protocol response.
            data = self.serial.read(max(1, min(256, self.serial.in_waiting)))
        except serial.SerialException as exc:
            raise ConnectionError(f"UART read failed: {exc}") from exc
        if not data:
            raise TimeoutError("UART actuator command timed out")
        return data

    def _read_available(self):
        try:
            if self.serial.timeout != 0:
                self.serial.timeout = 0
            count = min(4096, self.serial.in_waiting)
            return self.serial.read(count) if count else b""
        except serial.SerialException as exc:
            raise ConnectionError(f"UART read failed: {exc}") from exc

    def close(self):
        self.serial.close()
