from __future__ import annotations

import math
import random
import struct
import threading
import time

from servoscope.protocol.base import ControlMode, MotorState, SystemCommand, TriggerEdge
from servoscope.protocol.crc import crc16_modbus
from servoscope.protocol.default_binary import DefaultBinaryProtocol, HEADER, MAX_PAYLOAD_LEN, MsgId

from .base import BaseTransport


class MockMotorTransport(BaseTransport):
    """Realistic discrete-time 3-loop FOC servo simulator (runs at 1kHz telemetry).

    Features:
      - Current loop (Id/Iq PI + RL plant dynamics)
      - Velocity loop (PI + low-pass filtered feedback + inertia/viscous damping plant)
      - Position loop (PD + acceleration-limited velocity command)
      - Real-time PID parameter effect (changing Kp/Ki visibly alters overshoot/oscillation)
      - Calibration sequence, fault injection/clearing, Flash save simulation
      - High-speed 10kHz single-shot Trigger Scope capture simulation
    """

    def __init__(self, telemetry_hz: float = 1000.0, add_noise: bool = True) -> None:
        super().__init__()
        self.telemetry_hz = telemetry_hz
        self.add_noise = add_noise
        self._running = False
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._rx_buf = bytearray()

        # Default parameters matching config/params.yaml
        self.params: dict[int, float] = {
            1: 7.0,        # pole_pairs
            2: 0.35,       # phase_resistance (Ohm)
            3: 0.00025,    # phase_inductance (H)
            4: 0.085,      # torque_constant (Nm/A)
            10: 0.80,      # curr_kp
            11: 120.0,     # curr_ki
            12: 15.0,      # curr_limit
            20: 0.12,      # vel_kp
            21: 2.5,       # vel_ki
            22: 120.0,     # vel_lpf_hz
            23: 120.0,     # vel_limit
            30: 18.0,      # pos_kp
            31: 0.15,      # pos_kd
            32: 200.0,     # traj_accel
            40: 30.0,      # vbus_over
            41: 10.0,      # vbus_under
            42: 85.0,      # temp_limit
        }
        self._flash_backup = dict(self.params)

        # Plant & controller state
        self.state = MotorState.IDLE
        self.mode = ControlMode.DISABLED
        self.fault = 0
        self.target = 0.0

        self._vbus = 24.0
        self._temp_c = 36.5
        self._iq = 0.0
        self._id = 0.0
        self._iq_ref = 0.0
        self._vel = 0.0
        self._vel_filt = 0.0
        self._vel_ref = 0.0
        self._pos = 0.0
        self._pos_ref = 0.0
        self._prev_pos_err = 0.0

        # Integrators
        self._int_iq = 0.0
        self._int_id = 0.0
        self._int_vel = 0.0

        # Mechanical plant constants (small frameless BLDC + inertia load)
        self._inertia_j = 0.00035  # kg*m^2
        self._viscous_b = 0.0006   # N*m/(rad/s)
        self._calib_timer = 0.0

        # High-speed trigger scope state (10kHz internal sub-step)
        self._trig_armed = False
        self._trig_capturing = False
        self._trig_channel = 1
        self._trig_edge = TriggerEdge.RISING
        self._trig_threshold = 1.0
        self._trig_count = 512
        self._trig_prev_val = 0.0
        self._trig_buf: list[float] = []

        self._sim_time_s = 0.0
        self._rng = random.Random(42)

    @property
    def is_connected(self) -> bool:
        return self._running

    def connect(self) -> None:
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(
            target=self._sim_loop, name="MockMotorSim", daemon=True
        )
        self._thread.start()

    def disconnect(self) -> None:
        self._running = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=0.5)
        self._thread = None

    def inject_fault(self, fault_bit: int) -> None:
        with self._lock:
            self.fault |= fault_bit
            self.state = MotorState.FAULT
            self.mode = ControlMode.DISABLED
            self._iq_ref = 0.0

    def send(self, data: bytes) -> None:
        if not data or not self._running:
            return
        with self._lock:
            self._rx_buf.extend(data)
            responses = self._process_incoming_locked()
        for resp in responses:
            if self._rx_callback:
                self._rx_callback(resp)

    def _process_incoming_locked(self) -> list[bytes]:
        responses: list[bytes] = []
        while True:
            idx = self._rx_buf.find(HEADER)
            if idx == -1:
                self._rx_buf.clear()
                break
            if idx > 0:
                del self._rx_buf[:idx]
            if len(self._rx_buf) < 6:
                break
            msg_id = self._rx_buf[2]
            plen = self._rx_buf[3]
            if plen > MAX_PAYLOAD_LEN:
                del self._rx_buf[:1]
                continue
            total = 4 + plen + 2
            if len(self._rx_buf) < total:
                break
            body = self._rx_buf[2 : 4 + plen]
            rx_crc = struct.unpack_from("<H", self._rx_buf, 4 + plen)[0]
            if rx_crc != crc16_modbus(body):
                del self._rx_buf[:1]
                continue
            payload = bytes(self._rx_buf[4 : 4 + plen])
            del self._rx_buf[:total]
            responses.extend(self._handle_command_locked(msg_id, payload))
        return responses

    def _handle_command_locked(self, msg_id: int, payload: bytes) -> list[bytes]:
        out: list[bytes] = []
        if msg_id == MsgId.SET_TARGET and len(payload) == 5:
            mode_raw, target = struct.unpack("<Bf", payload)
            try:
                mode = ControlMode(mode_raw)
            except ValueError:
                return out
            if self.state != MotorState.FAULT:
                self.mode = mode
                self.target = target
                if mode == ControlMode.DISABLED:
                    self.state = MotorState.IDLE
                elif self.state == MotorState.IDLE:
                    self.state = MotorState.CLOSED_LOOP
            out.append(DefaultBinaryProtocol.encode_ack(msg_id, 0))

        elif msg_id == MsgId.SYSTEM_CMD and len(payload) == 3:
            cmd_raw, _arg = struct.unpack("<BH", payload)
            try:
                cmd = SystemCommand(cmd_raw)
            except ValueError:
                return out

            if cmd == SystemCommand.ESTOP_DISABLE:
                self.mode = ControlMode.DISABLED
                self.target = 0.0
                self._iq_ref = 0.0
                self._vel_ref = 0.0
                self._int_iq = 0.0
                self._int_id = 0.0
                self._int_vel = 0.0
                if self.state != MotorState.FAULT:
                    self.state = MotorState.IDLE
            elif cmd == SystemCommand.ENABLE:
                if self.fault == 0:
                    self.state = MotorState.CLOSED_LOOP
                    if self.mode == ControlMode.DISABLED:
                        self.mode = ControlMode.VELOCITY
                        self.target = 0.0
            elif cmd == SystemCommand.CALIBRATE_MOTOR_ENCODER:
                if self.fault == 0:
                    self.state = MotorState.CALIBRATING
                    self._calib_timer = 1.5
            elif cmd == SystemCommand.CLEAR_FAULT:
                self.fault = 0
                self.state = MotorState.IDLE
                self.mode = ControlMode.DISABLED
            elif cmd == SystemCommand.SAVE_TO_FLASH:
                self._flash_backup = dict(self.params)
            out.append(DefaultBinaryProtocol.encode_ack(cmd_raw, 0))

        elif msg_id == MsgId.PARAM_READ_REQ and len(payload) == 2:
            (pid,) = struct.unpack("<H", payload)
            if pid in self.params:
                out.append(
                    DefaultBinaryProtocol.encode_param_response(
                        pid, self.params[pid], is_write_ack=False, ok=True
                    )
                )
            else:
                out.append(
                    DefaultBinaryProtocol.encode_param_response(
                        pid, 0.0, is_write_ack=False, ok=False
                    )
                )

        elif msg_id == MsgId.PARAM_WRITE_REQ and len(payload) == 6:
            pid, val = struct.unpack("<Hf", payload)
            if pid in self.params:
                self.params[pid] = val
                out.append(
                    DefaultBinaryProtocol.encode_param_response(
                        pid, val, is_write_ack=True, ok=True
                    )
                )
            else:
                out.append(
                    DefaultBinaryProtocol.encode_param_response(
                        pid, val, is_write_ack=True, ok=False
                    )
                )

        elif msg_id == MsgId.TRIGGER_ARM_REQ and len(payload) == 8:
            ch_idx, edge_raw, threshold, count = struct.unpack("<BBfH", payload)
            self._trig_channel = max(0, min(7, ch_idx))
            self._trig_edge = TriggerEdge(edge_raw) if edge_raw in (0, 1) else TriggerEdge.RISING
            self._trig_threshold = threshold
            self._trig_count = max(32, min(2048, count))
            self._trig_buf.clear()
            self._trig_armed = True
            self._trig_capturing = False
            out.append(DefaultBinaryProtocol.encode_ack(msg_id, 0))

        return out

    def _sim_loop(self) -> None:
        dt_telem = 1.0 / self.telemetry_hz
        substeps = 10  # 10kHz inner current loop simulation
        dt_inner = dt_telem / substeps
        next_tick = time.perf_counter()

        while self._running:
            now = time.perf_counter()
            if now < next_tick:
                sleep_s = next_tick - now
                if sleep_s > 0.0015:
                    time.sleep(sleep_s - 0.001)
                else:
                    time.sleep(0.0002)
                continue

            # Catch up without runaway burst if OS paused the thread
            next_tick = max(next_tick + dt_telem, now - 0.005)
            frames_to_emit: list[bytes] = []

            with self._lock:
                for _ in range(substeps):
                    self._step_physics_locked(dt_inner)
                    trig_frames = self._step_trigger_locked()
                    if trig_frames:
                        frames_to_emit.extend(trig_frames)

                self._sim_time_s += dt_telem
                n = (lambda s: self._rng.gauss(0.0, s)) if self.add_noise else (lambda _: 0.0)
                channels = (
                    self._iq_ref,
                    self._iq + n(0.03),
                    self._id + n(0.02),
                    self._vel_ref,
                    self._vel_filt + n(0.08),
                    self._pos_ref,
                    self._pos + n(0.001),
                    self._vbus + n(0.03),
                )
                telem = DefaultBinaryProtocol.encode_telemetry(
                    timestamp_ms=int(self._sim_time_s * 1000.0),
                    state=self.state,
                    fault=self.fault,
                    temperature_c=self._temp_c,
                    channels=channels,
                )
                frames_to_emit.append(telem)

            cb = self._rx_callback
            if cb:
                for f in frames_to_emit:
                    cb(f)

    def _step_physics_locked(self, dt: float) -> None:
        rs = max(0.01, self.params[2])
        ls = max(1e-5, self.params[3])
        kt = max(0.005, self.params[4])
        curr_kp = self.params[10]
        curr_ki = self.params[11]
        curr_lim = max(0.2, self.params[12])
        vel_kp = self.params[20]
        vel_ki = self.params[21]
        vel_lpf_hz = max(5.0, self.params[22])
        vel_lim = max(1.0, self.params[23])
        pos_kp = self.params[30]
        pos_kd = self.params[31]

        # Calibration routine simulation
        if self.state == MotorState.CALIBRATING:
            self._calib_timer -= dt
            self._iq_ref = 1.5 * math.sin(2.0 * math.pi * 2.0 * self._sim_time_s)
            if self._calib_timer <= 0.0:
                self.state = MotorState.IDLE
                self._iq_ref = 0.0
                self.mode = ControlMode.DISABLED

        # Outer loops
        if self.state == MotorState.CLOSED_LOOP:
            if self.mode == ControlMode.POSITION:
                self._pos_ref = self.target
                pos_err = self._pos_ref - self._pos
                d_err = (pos_err - self._prev_pos_err) / dt
                self._prev_pos_err = pos_err
                self._vel_ref = max(-vel_lim, min(vel_lim, pos_kp * pos_err + pos_kd * d_err))
                vel_err = self._vel_ref - self._vel_filt
                self._int_vel = max(
                    -curr_lim, min(curr_lim, self._int_vel + vel_ki * vel_err * dt)
                )
                self._iq_ref = max(
                    -curr_lim, min(curr_lim, vel_kp * vel_err + self._int_vel)
                )
            elif self.mode == ControlMode.VELOCITY:
                self._vel_ref = max(-vel_lim, min(vel_lim, self.target))
                vel_err = self._vel_ref - self._vel_filt
                self._int_vel = max(
                    -curr_lim, min(curr_lim, self._int_vel + vel_ki * vel_err * dt)
                )
                self._iq_ref = max(
                    -curr_lim, min(curr_lim, vel_kp * vel_err + self._int_vel)
                )
            elif self.mode == ControlMode.TORQUE_IQ:
                self._iq_ref = max(-curr_lim, min(curr_lim, self.target))
                self._vel_ref = 0.0
                self._int_vel = 0.0
            elif self.mode == ControlMode.OPEN_LOOP_VOLTAGE:
                vq = max(-self._vbus * 0.5, min(self._vbus * 0.5, self.target))
                self._iq_ref = vq / rs
                self._vel_ref = 0.0
            else:
                self._iq_ref = 0.0
        elif self.state != MotorState.CALIBRATING:
            self._iq_ref = 0.0
            self._vel_ref = 0.0
            self._int_iq *= 0.98
            self._int_vel *= 0.98

        # Current loop PI -> Vq / Vd -> RL electrical dynamics
        v_max = self._vbus * 0.577
        if self.state in (MotorState.CLOSED_LOOP, MotorState.CALIBRATING):
            if self.mode == ControlMode.OPEN_LOOP_VOLTAGE and self.state == MotorState.CLOSED_LOOP:
                vq = max(-v_max, min(v_max, self.target))
                vd = 0.0
            else:
                e_q = self._iq_ref - self._iq
                self._int_iq = max(-v_max, min(v_max, self._int_iq + curr_ki * e_q * dt))
                vq = max(-v_max, min(v_max, curr_kp * e_q + self._int_iq + kt * self._vel))

                e_d = 0.0 - self._id
                self._int_id = max(-v_max, min(v_max, self._int_id + curr_ki * e_d * dt))
                vd = max(-v_max, min(v_max, curr_kp * e_d + self._int_id))
        else:
            vq = -rs * self._iq
            vd = -rs * self._id

        # Electrical ODE: L * di/dt = v - R*i - back_emf
        diq = (vq - rs * self._iq - kt * self._vel) / ls
        did = (vd - rs * self._id) / ls
        self._iq += diq * dt
        self._id += did * dt

        # Mechanical ODE: J * dw/dt = Kt*Iq - B*w - cogging
        cogging = 0.0015 * math.sin(self.params[1] * 2.0 * self._pos)
        torque = kt * self._iq - self._viscous_b * self._vel - cogging
        self._vel += (torque / self._inertia_j) * dt
        self._pos += self._vel * dt

        # First-order velocity LPF
        alpha = (2.0 * math.pi * vel_lpf_hz * dt) / (1.0 + 2.0 * math.pi * vel_lpf_hz * dt)
        self._vel_filt += alpha * (self._vel - self._vel_filt)

        # Bus voltage sag & thermal drift
        self._vbus = 24.0 - 0.04 * abs(self._iq)
        self._temp_c += ((35.0 + 0.35 * (self._iq ** 2)) - self._temp_c) * (dt * 0.15)

        # Overcurrent protection check (1.8x current limit triggers fault)
        if abs(self._iq) > curr_lim * 1.8 and self.state == MotorState.CLOSED_LOOP:
            self.fault |= 0x0004
            self.state = MotorState.FAULT
            self.mode = ControlMode.DISABLED

    def _step_trigger_locked(self) -> list[bytes]:
        if not self._trig_armed and not self._trig_capturing:
            return []
        vals = (
            self._iq_ref,
            self._iq,
            self._id,
            self._vel_ref,
            self._vel_filt,
            self._pos_ref,
            self._pos,
            self._vbus,
        )
        sample = vals[self._trig_channel]

        if self._trig_armed:
            crossed = (
                (self._trig_edge == TriggerEdge.RISING and self._trig_prev_val < self._trig_threshold <= sample)
                or (self._trig_edge == TriggerEdge.FALLING and self._trig_prev_val > self._trig_threshold >= sample)
            )
            self._trig_prev_val = sample
            if crossed:
                self._trig_armed = False
                self._trig_capturing = True
                self._trig_buf = [sample]
            return []

        if self._trig_capturing:
            self._trig_buf.append(sample)
            if len(self._trig_buf) >= self._trig_count:
                self._trig_capturing = False
                captured = list(self._trig_buf)
                self._trig_buf.clear()
                return DefaultBinaryProtocol.encode_trigger_chunks(
                    channel_index=self._trig_channel,
                    sample_rate_hz=self.telemetry_hz * 10.0,
                    samples=captured,
                )
        return []
