# AP_FarDriverThrottle review (hermes/fardriver-study)

Static review of the FarDriver throttle driver as of `v14.8-run` (branch base
`64413f1692`). No hardware was available during this review.

## What the driver does

- Serial protocol 100 (`SERIALx_PROTOCOL=100`), one instance, baud fixed at
  57600 in `init()`; task `fardriver_throttle_update` runs at 20 Hz.
- `Rover::fardriver_throttle_update()` passes `g2.motors.get_throttle()` to
  `AP_FarDriverThrottle::update()`.
- TX: 16-byte frame every 100 ms: `AA 00 power dir 00*10 sum_hi sum_lo`
  (`power` 0..100 %, `dir` 0=forward 1=reverse, checksum = sum of first 14
  bytes). Slew: up 1 %/send, down 2 %/send, reverse brake 5 %/send; on a
  direction change it brakes to 0, waits 1000 ms, then switches direction.
- RX: 27-byte frame `AA 00 ...` with checksum in bytes 25..26 (sum of first
  25 bytes). Fields: RPM [2:3], current A/4 [4:5], voltage V/10 [6:7],
  motor temp [8], ECU temp [9], SOC [11], line current A/4 [16:17], phase
  current A/4 [18:19].
- Telemetry: 6 `NAMED_VALUE_FLOAT` (`OUTBM_*`) per parsed frame and a
  STATUSTEXT (`OUTB_MOT: ...`) at most every 500 ms.
- Single parameter `OB_THR_MAX_RPM` (default 3000) - never used.

## Findings

### Critical

1. **Throttle scaling is wrong (UB / modulo wrap).**
   `AP_MotorsUGV::get_throttle()` is documented and used as percent
   (-100..100; `AP_MotorsUGV.h:52`, `Mode::get_pilot_desired_steering_and_speed`
   multiplies by 0.01, `mode_guided` multiplies normalized throttle by 100).
   `Rover::fardriver_throttle_update()` passes it raw, while
   `AP_FarDriverThrottle::update()` multiplies by `THROTTLE_PERCENT_SCALE`
   (100.0f) and casts to `uint8_t` **before** clamping. Casting an out-of-range
   float to `uint8_t` is UB; on gcc it truncates modulo 256:
   - 1 % stick -> 100 -> 100 % power
   - 50 % stick -> 5000 -> 136 -> clamped to 100 % power
   - 100 % stick -> 10000 -> 16 -> 16 % power
   - 25.6 % stick -> 2560 -> 0 -> 0 % power
   - -100 % -> 10000 -> 16 % power in reverse
   Git history: `ec779d1584` changed `get_throttle() / 100.0f` to
   `get_throttle()`, so earlier versions were normalized; the change broke the
   contract (`update()` still expects -1..1).
   Fix candidates (pick one convention and enforce it):
   - driver takes percent (-100..100), or
   - `Rover` passes `get_throttle() * 0.01f`; in the driver clamp/round the
     float (`constrain_float`, `lroundf`) **before** converting to `uint8_t`,
     guard against NaN.

### High

2. **No link/telemetry watchdog and no failsafe.**
   If telemetry stops or the UART dies, `update()` keeps sending the last
   ramped command at 10 Hz forever; there is no received-frame timeout, no
   warning, no forced zero. If the FC stops running, the drive simply sees no
   more frames (its behaviour then depends on the drive's own timeout, not on
   AP). No pre-arm check and no `using SERIALn` / init-failure message: with
   no matching `SERIALx_PROTOCOL=100` the driver silently becomes a no-op.
   Suggested: RX timestamp -> `link_ok()`, STATUSTEXT on init/telemetry loss,
   force target 0 + notify (and optionally disarm, like steering v14.8) after
   a timeout; expose a pre-arm check if throttle is required.

3. **Ramp-down is slow for failsafe.**
   `POWER_RAMP_DOWN_STEP=2` per 100 ms = 20 %/s, so 100 % -> 0 takes 5 s.
   A disarm (including the new steering failsafe) reaches 0 throttle command
   immediately, but FarDriver power only falls by 20 %/s. Reverse braking is
   50 %/s. Consider a faster failsafe/zero path or a tunable ramp.

### Medium

4. `OB_THR_MAX_RPM` is dead (defined, never read in `update()` or telemetry).
5. `init()` hardcodes 57600 and ignores `SERIALx_BAUD` (`mav_0_1.parm` sets
   `SERIAL4_BAUD=230`, `ports.parm` sets 57); use `find_baudrate()`.
6. GCS flood risk: six `send_named_float` calls per parsed RX frame, only the
   STATUSTEXT is throttled (500 ms). A real drive streaming frames fast would
   flood MAVLink; add a rate limit for named floats.
7. Command state (`CurrentPower`, `CurrentDir`, `ReverseDelayTimer`) is in
   function-static locals: not reset by `init()`, not observable in telemetry
   (no `OUTBM` field for commanded power/direction), hard to unit test.
   Direction flips on any sign change (no deadband) and holds power 0 for a
   full second each time.
8. Parser resync edge: in `STATE_WAIT_ID`, a second `0xAA` after a marker is
   discarded; if byte 1 != 0 it returns to `STATE_WAIT_MARKER` and loses the
   new marker instead of treating it as a fresh start (`fardriver_protocol.c`).
9. Test tooling drift: `outb_throttle_sim.py` emits the current 27-byte frame
   with the current offsets, but `fardriver_udp_listener.py` and
   `throttle_steering_check.py` still emit an old 17-byte frame with old
   offsets/checksum and will never parse. There is no SITL scenario for the
   throttle path (`outb_steer_sim.py` does not model FarDriver at all).
10. `charge_state` is taken from byte 11 in firmware; old scripts put it at
    byte 12. Verify against the real drive/ANK spec.

### Low / style

- `wscript` `use=[...]` lacks `GCS_MAVLink` (works only via transitive
  includes); uses private cast `(SerialProtocol)100` instead of
  `AP_SerialManager::SerialProtocl_Fardriver` (note the existing enum typo).
- `MAX_POWER_PERCENT` is float compared to `uint8_t`; use integer constants
  for power steps.
- Header guard is `#ifndef` instead of `#pragma once`; comments are Russian
  and mixed with style-inconsistent spacing; no `AP_Logger` telemetry logging.
- `FardriverTelemetry{}` is zeroed once per `update()`; good. TX space check
  skips the send without advancing `_last_send_ms`; good (retries next tick).
