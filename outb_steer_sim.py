#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""UDP Modbus RTU simulator for CL57R + NEMA23 steering (SERIAL5 protocol 101)."""

import argparse
import socket
import time

HOST = "0.0.0.0"
MODBUS_UDP_PORT = 14555

CL57R_STEPS_PER_REV = 4000
DEFAULT_MAX_RPM = 120
DEFAULT_ACCEL_MS = 400
DEFAULT_DECEL_MS = 400
# Soft mechanical stops for speed-mode limit seek (dual-limit cal).
# Full travel ≈ 2 * SPEED_HARD_STOP; keep in line with SITL OUT_REV*RATIO*PPR
# (2*10*4000=80000) so measured travel passes the plausibility check.
SPEED_HARD_STOP = 40000

# NEMA23 + 25:1 gearbox + rudder load (reflected inertia at motor shaft)
NEMA23_INERTIA_FACTOR = 1.35
NEMA23_COAST_DECEL_PPS2 = 180.0


class Nema23Motor:
    """CL57R position-mode motor with accel/decel ramps and mechanical inertia."""

    def __init__(self):
        self.position = 0.0
        self.velocity = 0.0
        self.driver_target = 0
        self.pending_cmd = 0
        self.max_rpm = DEFAULT_MAX_RPM
        self.max_rpm_signed = DEFAULT_MAX_RPM
        self.speed_mode = False
        self.accel_ms = DEFAULT_ACCEL_MS
        self.decel_ms = DEFAULT_DECEL_MS
        self.motor_enabled = False
        self.inertia_factor = NEMA23_INERTIA_FACTOR
        self.coast_decel = NEMA23_COAST_DECEL_PPS2
        self.status_word = 0
        self.error_code = 0
        self.track_err_limit = 8000
        self.encoder_lag_s = 0.0
        self.reported_position = 0.0
        self.home_done = False
        self.home_rpm = 0
        self.home_method = 17  # CL57R 0x0040: 17=X2 N-OT, 18=X1 P-OT
        self.home_finish_at = 0.0
        self.home_runs = 0
        # World-frame offset: encoder position + mech_offset = mechanical shaft.
        # Native MOTION_HOME zeros the encoder at the limit without moving the shaft.
        self.mech_offset = 0.0
        # When True, ignore position commands until alarm-clear (0x0037=0x0004).
        self.alarmed = False
        # Absolute/relative positioning mode from register 0x003A.
        self.abs_mode = False
        self.target_high = 0
        # When True, freeze shaft (no alarm) until cleared — HW stall / missing DI.
        self.force_stall = False
        # When True, report DI word 0 (limit switches disconnected).
        self.di_disabled = False
        # When True, force X1+X2 active (HW both-DI stuck).
        self.force_both_di = False

    def mech_pos(self):
        return self.position + self.mech_offset

    def di_word(self):
        # 0x0005: Bit1=X1 P-OT (positive end), Bit2=X2 N-OT (negative end),
        # per vendor doc. M17 homes negative toward X2; M18 positive toward X1.
        if self.di_disabled:
            return 0
        if self.force_both_di:
            return (1 << 1) | (1 << 2)
        word = 0
        margin = max(int(SPEED_HARD_STOP * 0.05), 200)
        mech = self.mech_pos()
        if mech >= SPEED_HARD_STOP - margin:
            word |= (1 << 1)  # X1 at positive hard stop (M18 target)
        if mech <= -SPEED_HARD_STOP + margin:
            word |= (1 << 2)  # X2 at negative hard stop (M17 target)
        return word

    def home_limit_encoder_target(self):
        """Encoder-space target for native MOTION_HOME given current mech_offset."""
        if self.home_method == 18:
            world = float(SPEED_HARD_STOP)
        else:
            world = float(-SPEED_HARD_STOP)
        return int(round(world - self.mech_offset))

    def apply_native_home_zero(self):
        """CL57R zeros position reference at the limit after MOTION_HOME."""
        self.mech_offset += self.position
        self.position = 0.0
        self.reported_position = 0.0
        self.driver_target = 0
        self.velocity = 0.0
        self.home_finish_at = 0.0
        self.home_done = True

    def refresh_status(self):
        status = 0
        if abs(self.position - self.driver_target) < 80 and abs(self.velocity) < 1:
            status |= 1 << 0
        if self.home_done:
            status |= 1 << 1
        if abs(self.velocity) > 1:
            status |= 1 << 2
        if self.alarmed:
            status |= 1 << 3
        if self.motor_enabled:
            status |= 1 << 4
        self.status_word = status

    @property
    def max_vel(self):
        return self.max_rpm * CL57R_STEPS_PER_REV / 60.0

    @property
    def max_accel(self):
        if self.accel_ms <= 0:
            return self.max_vel
        return self.max_vel / (self.accel_ms / 1000.0)

    @property
    def max_decel(self):
        if self.decel_ms <= 0:
            return self.max_vel
        return self.max_vel / (self.decel_ms / 1000.0)

    @property
    def actual_pos(self):
        return int(round(self.position))

    @property
    def encoder_pos(self):
        return int(round(self.reported_position))

    def set_driver_target(self, pos):
        self.driver_target = pos

    def set_pending_cmd(self, pos):
        # Target register write alone must not start motion (CL57R needs 0x0036 Bit0).
        self.pending_cmd = int(pos)

    def apply_motion_start(self, motion_word):
        """Start positioning only when Bit0 is set (official CL57R Modbus doc)."""
        if (motion_word & 0x0001) == 0:
            return False
        absolute = (motion_word & 0x0002) != 0 or self.abs_mode
        if absolute:
            # Absolute (0x003A selects the global mode)
            self.driver_target = self.pending_cmd
        else:
            # Relative
            self.driver_target = int(round(self.position)) + self.pending_cmd
        return True

    def clear_alarm(self):
        self.alarmed = False
        self.error_code = 0
        self.refresh_status()

    def raise_alarm(self):
        self.alarmed = True
        self.error_code = 4
        self.status_word |= (1 << 3)
        self.velocity = 0.0

    def update(self, dt_s, link_active):
        if dt_s <= 0:
            return

        if self.alarmed:
            # Frozen until alarm-clear.
            self.velocity = 0.0
            self.speed_mode = False
        elif self.home_finish_at > 0.0:
            self.speed_mode = False
            if self.force_stall and link_active:
                # Jam during native home: shaft frozen, home_done stays clear.
                self.velocity = 0.0
            else:
                error = self.driver_target - self.position
                if abs(error) > 80.0:
                    direction = 1.0 if error > 0 else -1.0
                    self.velocity = self.max_vel * 0.4 * direction
                    new_pos = self.position + self.velocity * dt_s
                    if ((self.position - self.driver_target) * (new_pos - self.driver_target)) <= 0:
                        self.position = float(self.driver_target)
                        self.velocity = 0.0
                    else:
                        self.position = new_pos
                else:
                    # Arrived at limit: CL57R native home zeros the position reference.
                    self.apply_native_home_zero()
        elif not self.motor_enabled:
            self.speed_mode = False
            self._decay_velocity(dt_s, self.max_decel * 2)
            self.position += self.velocity * dt_s
        elif self.force_stall and link_active:
            self.velocity = 0.0
            self.driver_target = int(round(self.position))
        elif self.speed_mode and link_active:
            # Continuous speed mode (0x0036 Bit3): run at signed MAX_SPD.
            direction = 1.0 if self.max_rpm_signed >= 0 else -1.0
            target_vel = self.max_vel * direction
            # Limit switches block further travel into the stop, not leave.
            # X1=P-OT at positive end blocks +vel; X2=N-OT at negative end blocks -vel.
            # Both set at once (stuck/floating switches) is inconclusive: do
            # not block, mirroring the firmware's mid-limit check.
            di = self.di_word()
            if di & (1 << 1) and not di & (1 << 2) and target_vel > 0:
                target_vel = 0.0
            if di & (1 << 2) and not di & (1 << 1) and target_vel < 0:
                target_vel = 0.0
            if abs(self.velocity - target_vel) < 1.0:
                self.velocity = target_vel
            elif self.velocity < target_vel:
                self.velocity = min(target_vel, self.velocity + self.max_accel * dt_s)
            else:
                self.velocity = max(target_vel, self.velocity - self.max_accel * dt_s)
            self.position += self.velocity * dt_s
            self.driver_target = int(round(self.position))
            # Hard stop in mechanical frame. Sitting on a limit after native
            # home must not alarm — only driving further into the stop.
            mech = self.mech_pos()
            if mech > SPEED_HARD_STOP and self.velocity > 0:
                self.position = float(SPEED_HARD_STOP - self.mech_offset)
                self.driver_target = int(round(self.position))
                self.velocity = 0.0
                self.raise_alarm()
                print(f"[CL57R Modbus Sim] ALARM raised at position={int(self.position)}")
            elif mech < -SPEED_HARD_STOP and self.velocity < 0:
                self.position = float(-SPEED_HARD_STOP - self.mech_offset)
                self.driver_target = int(round(self.position))
                self.velocity = 0.0
                self.raise_alarm()
                print(f"[CL57R Modbus Sim] ALARM raised at position={int(self.position)}")
            elif mech > SPEED_HARD_STOP:
                self.position = float(SPEED_HARD_STOP - self.mech_offset)
                self.driver_target = int(round(self.position))
            elif mech < -SPEED_HARD_STOP:
                self.position = float(-SPEED_HARD_STOP - self.mech_offset)
                self.driver_target = int(round(self.position))
        elif link_active:
            self._track_target(dt_s)
            new_pos = self.position + self.velocity * dt_s
            if ((self.position - self.driver_target) * (new_pos - self.driver_target)) < 0:
                self.position = float(self.driver_target)
                self.velocity = 0.0
            else:
                self.position = new_pos
            # Absolute-mode mechanical stop: clamp travel, and if still
            # commanded beyond the stop the drive stalls and alarms
            # (tracking error / OT), like the real CL57R.
            mech = self.mech_pos()
            if mech > SPEED_HARD_STOP:
                self.position = float(SPEED_HARD_STOP - self.mech_offset)
                self.velocity = 0.0
                if self.driver_target > int(round(self.position)):
                    self.raise_alarm()
                    print(f"[CL57R Modbus Sim] ALARM raised (jammed at +stop) pos={int(self.position)}")
            elif mech < -SPEED_HARD_STOP:
                self.position = float(-SPEED_HARD_STOP - self.mech_offset)
                self.velocity = 0.0
                if self.driver_target < int(round(self.position)):
                    self.raise_alarm()
                    print(f"[CL57R Modbus Sim] ALARM raised (jammed at -stop) pos={int(self.position)}")
        else:
            self._coast(dt_s)
            new_pos = self.position + self.velocity * dt_s
            if ((self.position - self.driver_target) * (new_pos - self.driver_target)) < 0:
                self.position = float(self.driver_target)
                self.velocity = 0.0
            else:
                self.position = new_pos

        lag = max(self.encoder_lag_s, 0.0)
        if lag > 0.0:
            alpha = min(dt_s / lag, 1.0)
            self.reported_position += (self.position - self.reported_position) * alpha
        else:
            self.reported_position = self.position

    def _decay_velocity(self, dt_s, decel):
        if abs(self.velocity) < 0.5:
            self.velocity = 0.0
            return
        step = decel * dt_s
        if self.velocity > 0:
            self.velocity = max(0.0, self.velocity - step)
        else:
            self.velocity = min(0.0, self.velocity + step)

    def _coast(self, dt_s):
        """Link lost: NEMA23 rotor + gearbox coast with friction."""
        self._decay_velocity(dt_s, self.coast_decel)

    def _track_target(self, dt_s):
        error = self.driver_target - self.position
        if abs(error) < 0.5 and abs(self.velocity) < 1.0:
            self.velocity = 0.0
            self.position = float(self.driver_target)
            return
        if abs(error) <= max(abs(self.velocity) * dt_s * 1.5, 80.0):
            self.position = float(self.driver_target)
            self.velocity = 0.0
            return

        direction = 1.0 if error > 0 else -1.0
        stop_dist = 0.5 * self.velocity * self.velocity / self.max_decel

        if direction * self.velocity < 0:
            # Reversing: brake the current motion first (reflected inertia
            # demands harder braking), then accelerate toward the target.
            desired_accel = direction * self.max_decel * self.inertia_factor
        elif abs(error) <= abs(stop_dist) + abs(self.velocity) * dt_s:
            # Brake for target
            desired_accel = -direction * self.max_decel
        else:
            # Accelerate toward target
            if abs(self.velocity) < self.max_vel:
                desired_accel = direction * self.max_accel
            else:
                desired_accel = 0.0

        self.velocity += desired_accel * dt_s
        self.velocity = max(-self.max_vel, min(self.max_vel, self.velocity))

        # Inertia overshoot: if braking hard but still moving past target
        if direction * (self.driver_target - self.position) < 0:
            if abs(self.driver_target - self.position) < abs(self.velocity) * dt_s * self.inertia_factor:
                self.velocity *= 0.85


motor = Nema23Motor()
sim_state = {
    "link_active": True,
    "link_drop_at": None,
    "link_restore_at": None,
    "link_schedule": [],
    "inject_schedule": [],
    "alarm_schedule": [],
    "start_time": 0.0,
    "last_rx_hex": "WAITING...",
    "init_count": 0,
    "packets_rx": 0,
    "packets_dropped": 0,
    "client_addr": None,
    "last_rx_at": 0.0,
    "telemetry_file": None,
    "control_file": None,
    "mute_reads": False,
    "mute_status": False,
    "last_cmd_target": 0,
}


def modbus_crc(data):
    crc = 0xFFFF
    for pos in data:
        crc ^= pos
        for _ in range(8):
            if (crc & 1) != 0:
                crc >>= 1
                crc ^= 0xA001
            else:
                crc >>= 1
    return crc


def decode_position_write(req):
    """Match AP_ModbusSteering: values[0]=high word, values[1]=low word."""
    high_word = (req[7] << 8) | req[8]
    low_word = (req[9] << 8) | req[10]
    if high_word & 0x8000:
        high_word -= 0x10000
    return (high_word << 16) | low_word


def encode_position(pos):
    pos_u = pos & 0xFFFFFFFF
    high_word = (pos_u >> 16) & 0xFFFF
    low_word = pos_u & 0xFFFF
    return high_word, low_word


def _log_telemetry(now, cmd_target):
    path = sim_state.get("telemetry_file")
    if path is None:
        return
    with open(path, "a", encoding="ascii") as fh:
        fh.write(f"{now:.3f},{cmd_target},{motor.actual_pos},{motor.encoder_pos},"
                 f"{motor.velocity:.1f},{abs(motor.driver_target - motor.position):.0f},"
                 f"{motor.error_code}\n")


def schedule_link_drops(drop_specs):
    """drop_specs: list of (delay_s, down_duration_s) from sim start."""
    sim_state["link_schedule"] = list(drop_specs)


def schedule_position_injections(inject_specs):
    """inject_specs: list of (delay_s, position_pulses)."""
    sim_state["inject_schedule"] = list(inject_specs)


def _inject_position(pos):
    motor.position = float(pos)
    motor.reported_position = float(pos)
    motor.driver_target = int(pos)
    motor.velocity = 0.0
    print(f"[CL57R Modbus Sim] INJECT position={int(pos)}")


def _raise_alarm_at(pos):
    """Freeze motor at pos and raise tracking-error alarm."""
    motor.position = float(pos)
    motor.reported_position = float(pos)
    motor.raise_alarm()
    print(f"[CL57R Modbus Sim] ALARM raised at position={int(pos)}")


def check_link_schedule(now):
    start = sim_state["start_time"]

    while sim_state["inject_schedule"]:
        delay_s, pos = sim_state["inject_schedule"][0]
        if now - start < delay_s:
            break
        sim_state["inject_schedule"].pop(0)
        _inject_position(pos)

    while sim_state["alarm_schedule"]:
        delay_s, pos = sim_state["alarm_schedule"][0]
        if now - start < delay_s:
            break
        sim_state["alarm_schedule"].pop(0)
        _raise_alarm_at(pos)

    while sim_state["link_schedule"]:
        delay_s, down_duration = sim_state["link_schedule"][0]
        if now - start < delay_s:
            break
        sim_state["link_schedule"].pop(0)
        sim_state["link_drop_at"] = now
        sim_state["link_restore_at"] = now + down_duration
        print(f"[CL57R Modbus Sim] Scheduled link drop for {down_duration}s")

    if sim_state["link_drop_at"] is not None and now >= sim_state["link_drop_at"]:
        if sim_state["link_active"]:
            sim_state["link_active"] = False
            print(f"[CL57R Modbus Sim] LINK DOWN (inertia coast v={motor.velocity:+.0f} pps)")
        sim_state["link_drop_at"] = None

    if sim_state["link_restore_at"] is not None and now >= sim_state["link_restore_at"]:
        if not sim_state["link_active"]:
            sim_state["link_active"] = True
            print(f"[CL57R Modbus Sim] LINK UP (pos={motor.actual_pos} v={motor.velocity:+.0f} pps)")
        sim_state["link_restore_at"] = None


def poll_control_file(now):
    """Apply one-shot commands from --control-file (see parse_args help)."""
    global SPEED_HARD_STOP
    path = sim_state.get("control_file")
    if not path:
        return
    try:
        with open(path, "r", encoding="ascii") as fh:
            lines = [ln.strip() for ln in fh.readlines() if ln.strip()]
    except FileNotFoundError:
        return
    except OSError:
        return
    if not lines:
        return
    # Consume file so each command runs once.
    try:
        open(path, "w", encoding="ascii").close()
    except OSError:
        return
    for line in lines:
        parts = line.split()
        if not parts:
            continue
        cmd = parts[0].upper()
        if cmd == "DROP" and len(parts) >= 2:
            duration = float(parts[1])
            sim_state["link_drop_at"] = now
            sim_state["link_restore_at"] = now + duration
            print(f"[CL57R Modbus Sim] Control DROP {duration}s")
        elif cmd == "ALARM" and len(parts) >= 2:
            _raise_alarm_at(int(float(parts[1])))
            print("[CL57R Modbus Sim] Control ALARM")
        elif cmd == "ALARM":
            _raise_alarm_at(motor.actual_pos)
            print("[CL57R Modbus Sim] Control ALARM (current pos)")
        elif cmd == "MUTE":
            sim_state["mute_reads"] = True
            print("[CL57R Modbus Sim] Control MUTE reads")
        elif cmd == "UNMUTE":
            sim_state["mute_reads"] = False
            print("[CL57R Modbus Sim] Control UNMUTE reads")
        elif cmd == "MUTESTAT":
            # Stop answering status (0x0003) reads: the consumer keeps the
            # last status word until UNMUTESTAT.
            sim_state["mute_status"] = True
            print("[CL57R Modbus Sim] Control MUTESTAT (status reads muted)")
        elif cmd == "UNMUTESTAT":
            sim_state["mute_status"] = False
            print("[CL57R Modbus Sim] Control UNMUTESTAT")
        elif cmd == "STALL":
            motor.force_stall = True
            motor.velocity = 0.0
            motor.driver_target = int(round(motor.position))
            print(f"[CL57R Modbus Sim] Control STALL at pos={int(motor.position)}")
        elif cmd == "UNSTALL":
            motor.force_stall = False
            print("[CL57R Modbus Sim] Control UNSTALL")
        elif cmd == "NODI":
            motor.di_disabled = True
            print("[CL57R Modbus Sim] Control NODI (DI forced off)")
        elif cmd == "DI":
            motor.di_disabled = False
            print("[CL57R Modbus Sim] Control DI enabled")
        elif cmd == "BOTHDI":
            motor.force_both_di = True
            print("[CL57R Modbus Sim] Control BOTHDI (X1+X2 forced on)")
        elif cmd == "NOBOTHDI":
            motor.force_both_di = False
            print("[CL57R Modbus Sim] Control NOBOTHDI")
        elif cmd == "SETSTOP" and len(parts) >= 2:
            # Shrink the mechanical travel (e.g. linkage drift): the firmware
            # still commands the calibrated range, so it now jams on the stop.
            SPEED_HARD_STOP = int(float(parts[1]))
            print(f"[CL57R Modbus Sim] Control SETSTOP {SPEED_HARD_STOP}")
        else:
            print(f"[CL57R Modbus Sim] Unknown control cmd: {line}")


def handle_write_single(reg_addr, val):
    if reg_addr == 0x0030:
        pass  # start speed
    elif reg_addr == 0x0033:
        # Signed RPM (-3000..3000) per CL57R doc.
        if val >= 0x8000:
            motor.max_rpm_signed = val - 0x10000
        else:
            motor.max_rpm_signed = val
        motor.max_rpm = abs(motor.max_rpm_signed)
        print(f"[CL57R Modbus Sim] MAX_SPD={motor.max_rpm_signed}")
    elif reg_addr == 0x0031:
        motor.accel_ms = val
    elif reg_addr == 0x0032:
        motor.decel_ms = val
    elif reg_addr == 0x0040:
        motor.home_method = 18 if val == 18 else 17
        print(f"[CL57R Modbus Sim] HOME_METHOD=M{motor.home_method}")
    elif reg_addr == 0x0041:
        motor.home_rpm = val
        print(f"[CL57R Modbus Sim] HOME_SPD={val}")
    elif reg_addr == 0x0038:
        motor.motor_enabled = (val == 0x0001)
        if not motor.motor_enabled:
            motor.velocity = 0.0
            motor.speed_mode = False
            print("[CL57R Modbus Sim] MOTOR DISABLE")
    elif reg_addr == 0x0037 and val == 0x0004:
        print("[CL57R Modbus Sim] ALARM CLEAR write")
        if motor.alarmed:
            print("[CL57R Modbus Sim] ALARM CLEARED by driver")
        motor.clear_alarm()
    elif reg_addr == 0x0037 and val == 0x0008:
        # AUX POS_ZERO: re-zero encoder without moving the shaft.
        motor.mech_offset += motor.position
        motor.position = 0.0
        motor.reported_position = 0.0
        motor.driver_target = 0
        motor.pending_cmd = 0
        motor.velocity = 0.0
        motor.home_done = False
        print(f"[CL57R Modbus Sim] POSITION ZEROED off={int(motor.mech_offset)}")
    elif reg_addr == 0x0052:
        motor.track_err_limit = val
    elif reg_addr == 0x003A:
        motor.abs_mode = (val == 0x0001)
    elif reg_addr == 0x0034:
        # Target high word (FC06 path used by the firmware)
        motor.target_high = val
        print(f"[CL57R Modbus Sim] TARGET_HI={val}")
    elif reg_addr == 0x0035:
        # Target low word: combine and latch as the pending command
        combined = ((motor.target_high & 0xFFFF) << 16) | (val & 0xFFFF)
        if combined & 0x80000000:
            combined -= 0x100000000
        motor.set_pending_cmd(combined)
        print(f"[CL57R Modbus Sim] TARGET_LO={val} target={combined}")
    elif reg_addr == 0x0036 and (val & 0x0010):
        motor.clear_alarm()
        motor.speed_mode = False
        motor.home_done = False
        motor.home_runs += 1
        motor.home_finish_at = time.time() + 1.5
        motor.driver_target = motor.home_limit_encoder_target()
        if motor.home_rpm:
            motor.max_rpm = motor.home_rpm
            motor.max_rpm_signed = motor.home_rpm
        print(f"[CL57R Modbus Sim] HOME START #{motor.home_runs} "
              f"M{motor.home_method} target={motor.driver_target}")
    elif reg_addr == 0x0036 and (val & 0x0008):
        motor.speed_mode = True
        print(f"[CL57R Modbus Sim] SPEED START rpm={motor.max_rpm_signed}")
    elif reg_addr == 0x0036 and (val & 0x0020):
        motor.speed_mode = False
        # Keep force_stall across STOP — only UNSTALL clears it (HW jam).
        motor.velocity = 0.0
        motor.driver_target = int(round(motor.position))
        print("[CL57R Modbus Sim] MOTION STOP")
    elif reg_addr == 0x0036 and (val & 0x0001):
        motor.speed_mode = False
        if motor.apply_motion_start(val):
            print(f"[CL57R Modbus Sim] MOTION START 0x{val:04X} target={motor.driver_target}")
    elif reg_addr == 0x0036:
        # Bit1 alone (0x0002) or other bits without Bit0 must not start motion.
        print(f"[CL57R Modbus Sim] MOTION write 0x{val:04X} (no start)")


def _safe_print(msg):
    try:
        print(msg)
    except (OSError, ValueError):
        pass


def _tcp_connect(host, port):
    while True:
        try:
            conn = socket.create_connection((host, port), timeout=2)
            conn.settimeout(None)
            _safe_print(f"[CL57R Modbus Sim] TCP connected to {host}:{port}")
            return conn
        except OSError as exc:
            _safe_print(f"[CL57R Modbus Sim] TCP connect {host}:{port} retry: {exc}")
            time.sleep(0.5)


def run_modbus_simulator(link_drop_delay=None, link_down_duration=None, encoder_lag_ms=0.0,
                         telemetry_file=None, link_drops=None, inject_positions=None,
                         alarm_events=None, mute_reads=False, control_file=None,
                         tcp_target=None):
    motor.encoder_lag_s = encoder_lag_ms / 1000.0
    motor.reported_position = motor.position
    sim_state["telemetry_file"] = telemetry_file
    sim_state["control_file"] = control_file
    sim_state["mute_reads"] = bool(mute_reads)
    sim_state["start_time"] = time.time()
    sim_state["link_schedule"] = []
    sim_state["inject_schedule"] = []
    sim_state["alarm_schedule"] = list(alarm_events) if alarm_events else []
    if telemetry_file:
        with open(telemetry_file, "w", encoding="ascii") as fh:
            fh.write("t,cmd_target,actual,encoder,vel,follow,err\n")
    if control_file:
        try:
            open(control_file, "w", encoding="ascii").close()
        except OSError:
            pass
        print(f"[CL57R Modbus Sim] Control file: {control_file}")
    if link_drops:
        schedule_link_drops(link_drops)
        print(f"[CL57R Modbus Sim] Link drop schedule: {link_drops}")
    if inject_positions:
        schedule_position_injections(inject_positions)
        print(f"[CL57R Modbus Sim] Position inject schedule: {inject_positions}")
    if alarm_events:
        print(f"[CL57R Modbus Sim] Alarm schedule: {alarm_events}")
    conn = None
    if tcp_target:
        host, port = tcp_target.rsplit(":", 1)
        conn = _tcp_connect(host, int(port))
        print(f"[CL57R Modbus Sim] NEMA23 inertia model, TCP {tcp_target}")
    else:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((HOST, MODBUS_UDP_PORT))
        print(f"[CL57R Modbus Sim] NEMA23 inertia model, UDP {MODBUS_UDP_PORT}")
    if link_drop_delay is not None and link_down_duration is not None:
        sim_state["link_drop_at"] = time.time() + link_drop_delay
        sim_state["link_restore_at"] = time.time() + link_drop_delay + link_down_duration
        print(f"[CL57R Modbus Sim] Scheduled link drop in {link_drop_delay}s for {link_down_duration}s")

    raw_buffer = bytearray()
    last_log_time = time.time()
    last_physics_time = time.time()
    enable_writes = 0

    while True:
        try:
            now = time.time()
            check_link_schedule(now)
            poll_control_file(now)

            # A truncated datagram (host-side UART buffering quirks) leaves a
            # partial frame that would otherwise stall the parser forever.
            if raw_buffer and now - sim_state["last_rx_at"] > 0.12:
                print(f"[WIRE drop-stale] {len(raw_buffer)} bytes "
                      f"{raw_buffer.hex()}")
                raw_buffer.clear()
            dt_s = now - last_physics_time
            motor.update(dt_s, sim_state["link_active"])
            last_physics_time = now

            if conn is not None:
                conn.settimeout(0.02)
                try:
                    data = conn.recv(1024)
                    sim_state["last_rx_at"] = time.time()
                    if not data:
                        # FCU closed or link lost: reconnect
                        conn = _tcp_connect(host, int(port))
                        addr = None
                    else:
                        addr = "tcp"
                        raw_buffer.extend(data)
                except socket.timeout:
                    addr = None
                except OSError:
                    conn = _tcp_connect(host, int(port))
                    addr = None
            else:
                sock.settimeout(0.02)
                try:
                    data, addr = sock.recvfrom(1024)
                    sim_state["last_rx_at"] = time.time()
                    # Pin the client: answer only the first valid requester. A
                    # stray datagram on this port (probing tools) must not hijack
                    # the reply address, or the FCU goes deaf mid-test while its
                    # own requests keep being received.
                    if sim_state["client_addr"] is not None and addr != sim_state["client_addr"]:
                        print(f"[WIRE RX-ignore] {addr} {data.hex()}")
                        continue
                    raw_buffer.extend(data)
                except socket.timeout:
                    addr = None

            if not sim_state["link_active"]:
                raw_buffer.clear()
            else:
                while len(raw_buffer) >= 4:
                    slave_id = raw_buffer[0]
                    func_code = raw_buffer[1]

                    if func_code == 0x06:
                        frame_len = 8
                    elif func_code == 0x10:
                        if len(raw_buffer) < 7:
                            break
                        bytes_count = raw_buffer[6]
                        frame_len = 7 + bytes_count + 2
                    elif func_code == 0x03:
                        frame_len = 8
                    else:
                        raw_buffer.pop(0)
                        continue

                    if len(raw_buffer) < frame_len:
                        break

                    req = raw_buffer[:frame_len]
                    del raw_buffer[:frame_len]

                    received_crc = (req[-1] << 8) | req[-2]
                    if modbus_crc(req[:-2]) != received_crc:
                        continue
                    if sim_state["client_addr"] is None:
                        sim_state["client_addr"] = addr

                    sim_state["packets_rx"] += 1
                    sim_state["last_rx_hex"] = req.hex().upper()
                    reg_addr = (req[2] << 8) | req[3]
                    response = bytearray()

                    if func_code == 0x06:
                        val = (req[4] << 8) | req[5]
                        handle_write_single(reg_addr, val)
                        if reg_addr == 0x0038 and val == 0x0001:
                            enable_writes += 1
                            sim_state["init_count"] = enable_writes
                            print(f"[CL57R Modbus Sim] INIT #{enable_writes} motor enable")
                        elif reg_addr == 0x0038 and val == 0x0000:
                            pass
                        response.extend(req[:6])

                    elif func_code == 0x10:
                        if reg_addr == 0x0034 and len(req) >= 13:
                            cmd = decode_position_write(req)
                            motor.set_pending_cmd(cmd)
                            sim_state["last_cmd_target"] = cmd
                            _log_telemetry(now, cmd)
                        response.append(slave_id)
                        response.append(0x10)
                        response.extend(req[2:6])

                    elif func_code == 0x03:
                        if sim_state.get("mute_reads"):
                            pass
                        elif reg_addr == 0x0007:
                            high_word, low_word = encode_position(motor.encoder_pos)
                            response.append(slave_id)
                            response.append(0x03)
                            response.append(0x04)
                            response.append((high_word >> 8) & 0xFF)
                            response.append(high_word & 0xFF)
                            response.append((low_word >> 8) & 0xFF)
                            response.append(low_word & 0xFF)
                        elif reg_addr == 0x0003:
                            if sim_state["mute_status"]:
                                pass
                            else:
                                motor.refresh_status()
                                qty = (req[4] << 8) | req[5]
                                response.append(slave_id)
                                response.append(0x03)
                                response.append(0x02 if qty <= 1 else (0x04 if qty == 2 else 0x06))
                                response.append(0)
                                response.append(motor.status_word & 0xFF)
                                if qty >= 2:
                                    response.append(0)
                                    response.append(motor.error_code & 0xFF)
                                if qty >= 3:
                                    di = motor.di_word()
                                    response.append((di >> 8) & 0xFF)
                                    response.append(di & 0xFF)
                        elif reg_addr == 0x0005:
                            di = motor.di_word()
                            response.append(slave_id)
                            response.append(0x03)
                            response.append(0x02)
                            response.append((di >> 8) & 0xFF)
                            response.append(di & 0xFF)

                    if len(response) > 0 and addr is not None:
                        crc = modbus_crc(response)
                        response.append(crc & 0xFF)
                        response.append((crc >> 8) & 0xFF)
                        if conn is not None:
                            try:
                                conn.sendall(bytes(response))
                            except OSError:
                                pass
                        else:
                            sock.sendto(response, addr)
                    elif len(response) > 0:
                        sim_state["packets_dropped"] += 1

            if now - last_log_time >= 2.0:
                link = "UP" if sim_state["link_active"] else "DOWN"
                follow = int(abs(motor.driver_target - motor.position))
                enc_lag = motor.actual_pos - motor.encoder_pos
                alarm = "ALARM" if motor.alarmed else "ok"
                print(f"[STEER] link={link} pos={motor.actual_pos:7d} enc={motor.encoder_pos:7d} "
                      f"target={motor.driver_target:7d} vel={motor.velocity:+7.0f}pps "
                      f"follow={follow:6d} enc_lag={enc_lag:+5d} err={motor.error_code} "
                      f"{alarm} inits={sim_state['init_count']}")
                last_log_time = now

        except Exception as e:
            print(f"[Modbus Error] {e}")
            raw_buffer.clear()
            time.sleep(0.1)


def parse_args():
    parser = argparse.ArgumentParser(description="CL57R/NEMA23 Modbus UDP simulator")
    parser.add_argument("--link-drop-delay", type=float, default=None,
                        help="Seconds after start to drop Modbus link")
    parser.add_argument("--link-down-duration", type=float, default=None,
                        help="Seconds to keep link down before restore")
    parser.add_argument("--encoder-lag-ms", type=float, default=0.0,
                        help="Encoder read lag in milliseconds (simulates stale feedback)")
    parser.add_argument("--telemetry-file", type=str, default=None,
                        help="CSV log of position commands and motor state")
    parser.add_argument("--link-drops", type=str, default=None,
                        help="Comma-separated drop:duration pairs in seconds, e.g. 10:5,30:5")
    parser.add_argument("--inject-positions", type=str, default=None,
                        help="Comma-separated delay:position pairs, e.g. 8:-310000")
    parser.add_argument("--alarm-events", type=str, default=None,
                        help="Comma-separated delay:position pairs to raise tracking-error alarm")
    parser.add_argument("--mute-reads", action="store_true",
                        help="Ack writes but never reply to 0x03 (encoder/status)")
    parser.add_argument("--control-file", type=str, default=None,
                        help="Path polled for runtime cmds: DROP <s>, ALARM [pos], MUTE, UNMUTE, "
                             "STALL/UNSTALL, NODI/DI, BOTHDI/NOBOTHDI, SETSTOP <pulses>")
    parser.add_argument("--tcp", type=str, default=None,
                        help="Connect to the FCU over TCP (host:port) instead of UDP 14555")
    return parser.parse_args()


def _parse_pairs(spec, names):
    if spec is None:
        return None
    result = []
    for item in spec.split(","):
        parts = item.strip().split(":")
        if len(parts) != 2:
            raise SystemExit(f"Invalid {names} spec: {item}")
        result.append((float(parts[0]), float(parts[1]) if names == "link" else int(float(parts[1]))))
    return result


if __name__ == "__main__":
    args = parse_args()
    drop_delay = args.link_drop_delay
    down_duration = args.link_down_duration
    link_drops = _parse_pairs(args.link_drops, "link")
    inject_positions = _parse_pairs(args.inject_positions, "inject")
    alarm_events = _parse_pairs(args.alarm_events, "alarm")
    if (drop_delay is None) != (down_duration is None):
        raise SystemExit("Both --link-drop-delay and --link-down-duration are required together")
    if drop_delay is not None and link_drops is not None:
        raise SystemExit("Use either --link-drop-delay or --link-drops, not both")
    if drop_delay is not None:
        link_drops = [(drop_delay, down_duration)]
    run_modbus_simulator(drop_delay, down_duration, args.encoder_lag_ms, args.telemetry_file,
                         link_drops, inject_positions, alarm_events, args.mute_reads,
                         args.control_file, args.tcp)
