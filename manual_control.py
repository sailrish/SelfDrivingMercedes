"""
manual_control.py  -  Self-Driving Mercedes: manual (remote-control) driving

Drives the car from discrete user commands -- faster/slower, steer left/right,
all stop -- on an already-connected, homed BuWizz. Used by DriveServer.py's
/ws/control WebSocket.

Driving works like a car's gearbox and throttle: a gear, Drive or Reverse,
and a throttle of 0 (stopped) to 6 (full speed) in that gear, each "faster" /
"slower" moving one step ("slower" stops at 0, it never reverses). Picking the
other gear while stopped just switches; while moving, the driver does what a
person would, one plain command at a time: "slower" every GEAR_RAMP_STEP_S
down to 0, waits for the car to stop, switches gear, straightens the
wheels and then "faster" to 1, a tick apart. Any switch of direction, stopped
or moving, straightens the wheels on the tick after it (as if STRAIGHT were
pressed), unless the user steers first. Each step is reported through on_auto_command, so the
recording shows those steps, not one composite action. STOP, a throttle
command, the current gear again, a safety stop or the sensor going down
cancels it on the way. STOP (and a safety stop) also parks: `parked` is
what the page shows as P, until a gear is picked or "faster" moves off in the
gear last selected; control starts parked. Internally the speed is one signed level,
-6 (full reverse) .. 0 .. +6 (full forward). Steering runs from -2 (full
left) through 0 (straight) to +2 (full right), one level per command. The
methods only change those targets; one loop sends them to the brick 20 times a
second (a single 0x31 packet carrying drive PWM and steering degrees) and feeds
the watchdog, so a button press never waits on Bluetooth.

The loop also enforces four safety stops, all of which drop the speed to 0
(and so brake the drive):
    - front sensor down: missing, or no valid reading for
      car_control.SENSOR_DOWN_S -- and while it's down the speed stays at 0,
      forward and reverse (steering still works)
    - dead-man: nothing heard from the controlling page for DEADMAN_S seconds
    - front sensor: an obstacle within stop_distance() while going forward --
      further away the faster the car is going (reverse still works, so the
      car can back away)
    - stall: drive power on but the drive motor not turning (see
      car_control.StallDetector), e.g. pushing against something

And it gives control back on its own (ending run()) once the car has been
stopped, with no driving command, for IDLE_RELEASE_S -- so a page left in
control doesn't keep the car armed, or keep recording, unattended.
"""

import asyncio
import time

import car_control
from car_control import (DRIVE_PORT, STALL_VEL, STEER_PORT, WATCHDOG_FEED,
                         feed_watchdog, motor_ext_packet, motor_packet, send,
                         steer_target)

# PWM for each forward speed level 1-6 (reverse uses the same values, negated).
# Level 0 is stopped. The car barely moves much below ~84, so the levels start
# there and climb in steps of 8, topping out at 120.
SPEED_PWM = (0, 84, 92, 100, 108, 116, 120)
SPEED_LEVELS = len(SPEED_PWM) - 1

# Estimated ground speed from the brick's drive velocity reading, and the
# velocity each speed level settles at, both measured from telemetry on the
# car (2026-11-08): approaching a wall straight ahead, the distance shrank by
# 5.6 mm/s per unit of velocity (middle half of 253 samples: 4.4-6.7).
MM_PER_VEL = 5.6
STEADY_VEL_FORWARD = (0, 21, 34, 58, 83, 90, 93)    # by speed level 0..6
STEADY_VEL_REVERSE = (0, 25, 47, 65, 89, 99, 118)   # reverse runs faster
STEER_LEVELS = 2       # levels each side of center; the last one is full lock
DRIVE, REVERSE = 1, -1 # gears, as the sign they give the speed level
GEAR_RAMP_STEP_S = 0.2 # throttle step-down interval for a gear change on the move

DEADMAN_S = 1.0        # stop driving if the page goes quiet this long
IDLE_RELEASE_S = 60.0  # release control after this long stopped and untouched
LOOP_HZ = 20
RATE_LOG_S = 10.0      # log the loop and sensor rates this often while engaged

# The front-sensor stop distance grows with the measured drive speed: the car
# covers more ground between sensor readings, and coasts or brakes further,
# when it's going faster. Linear from STOP_MM_SLOW at the slowest speed (vel
# about 25 at PWM 84) to STOP_MM_FAST at full speed (vel about 110 at PWM 120).
STOP_MM_SLOW, STOP_MM_FAST = 200, 350
STOP_VEL_SLOW, STOP_VEL_FAST = 25, 110
# Brake flag for the drive port in motor packets: with it set, zero power
# brakes the motor instead of letting it coast. Set whenever the speed is 0,
# so STOP and the safety stops stop the car quickly.
DRIVE_BRAKE = 1 << (DRIVE_PORT - 1)


def speed_pwm(level):
    """Drive PWM for a signed speed level."""
    pwm = SPEED_PWM[abs(level)]
    return pwm if level >= 0 else -pwm


def speed_ms(vel):
    """Estimated ground speed (m/s, signed) for a drive velocity reading."""
    return round(vel * MM_PER_VEL / 1000, 2)


def expected_speed_ms(level):
    """Estimated ground speed (m/s, signed) a speed level settles at."""
    table = STEADY_VEL_FORWARD if level >= 0 else STEADY_VEL_REVERSE
    return speed_ms(table[abs(level)] * (1 if level >= 0 else -1))


def stop_distance(vel):
    """Front-sensor stop distance (mm) for a measured drive velocity; the
    longest if the velocity isn't known."""
    if vel is None:
        return STOP_MM_FAST
    frac = (abs(vel) - STOP_VEL_SLOW) / (STOP_VEL_FAST - STOP_VEL_SLOW)
    return round(STOP_MM_SLOW + max(0.0, min(1.0, frac)) * (STOP_MM_FAST - STOP_MM_SLOW))


def steer_frac(level):
    """Fraction of full lock (-1 left .. +1 right) for a signed steering level."""
    return level / STEER_LEVELS


class ManualDriver:
    """Remote-control driving on one BuWizz connection. Call run() as a task
    (holding the server's car lock), change the targets with the command
    methods, and end it with request_stop(). If given, `on_stall(pwm, vel)` is
    called when the drive stalls, `on_safety_stop(reason, speed)` when a
    safety stop drops the speed from `speed` to 0, `on_tick(driver, pwm,
    target, brake)` after each tick's packet is sent (the session recorder),
    `on_idle(seconds)` when it releases control for being idle, and
    `on_auto_command(event, before)` for each step it takes by itself for a
    gear change (event "SLOWER", "GEAR_D" / "GEAR_R", "STRAIGHT" or "FASTER";
    `before` is (speed, steer, gear) beforehand)."""

    def __init__(self, client, char, on_safety_stop=None, on_stall=None,
                 on_tick=None, on_idle=None, on_auto_command=None):
        self.client = client
        self.char = char
        self.on_safety_stop = on_safety_stop
        self.on_stall = on_stall
        self.on_tick = on_tick
        self.on_idle = on_idle
        self.on_auto_command = on_auto_command
        self.last_active = time.monotonic()  # last driving command or movement
        self._stall = car_control.StallDetector()
        self.speed = 0                 # -SPEED_LEVELS .. +SPEED_LEVELS
        self.gear = DRIVE              # DRIVE or REVERSE; the speed's sign
        self.parked = True             # stopped with STOP: the page shows P
        self.pending_gear = None       # gear to switch to once stopped, if any
        self._resume = False           # gear just switched: throttle 1 next tick
        # Ticks until the wheels are straightened after a gear switch (None: not
        # due). A switch while stopped waits 2, so the user's GEAR press (on
        # the next row) and the auto STRAIGHT land on rows of their own.
        self._straighten_in = None
        self._next_ramp = 0.0          # when the next throttle step-down is due
        self.steer = 0                 # -STEER_LEVELS .. +STEER_LEVELS
        self.last_heard = time.time()
        self.homing = False            # True while recenter() probes the stops
        self._stop = asyncio.Event()
        # Held for each send, and for the whole of a re-home, so the two
        # never interleave packets.
        self._link = asyncio.Lock()

    # ---- commands (no awaits: they only change targets) ---------------------
    def heard_from(self):
        """The controlling page is still there (any message counts)."""
        self.last_heard = time.time()

    def mark_active(self):
        """Someone is driving (a pad button, recenter or trim): restart the
        idle clock. Pings don't count."""
        self.last_active = time.monotonic()

    def faster(self):
        """One throttle step up, in the current gear (cancels a gear change
        on the way)."""
        self._cancel_gear_change()
        self.parked = False
        self.set_speed(self.gear * (abs(self.speed) + 1))

    def slower(self):
        """One throttle step down; stays at 0 (never reverses). Cancels a gear
        change on the way."""
        self._cancel_gear_change()
        self.set_speed(self.gear * max(0, abs(self.speed) - 1))

    def stopped(self):
        """Throttle at 0 and the drive motor actually stopped: the gear can
        switch without the car slamming from one direction into the other."""
        vel = car_control.drive_vel()
        return self.speed == 0 and (vel is None or abs(vel) < STALL_VEL)

    def drive_gear(self):
        self.request_gear(DRIVE)

    def reverse_gear(self):
        self.request_gear(REVERSE)

    def request_gear(self, gear):
        """Pick a gear. Stopped, it just switches. Moving, the loop slows the
        car to a stop, switches and moves off at throttle 1 (see
        _step_gear_change). Asking for the current gear cancels that. Any
        gear press leaves Park."""
        self.parked = False
        if gear == self.gear:
            self._cancel_gear_change()
        elif self.stopped():
            self._cancel_gear_change()
            self.gear, self._straighten_in = gear, 2
        elif self.pending_gear != gear:
            self.pending_gear = gear
            self._next_ramp = time.monotonic()      # first step on the next tick

    def turn_right(self):
        self._straighten_in = None                 # the user's steering wins
        self.set_steer(self.steer + 1)

    def turn_left(self):
        self._straighten_in = None
        self.set_steer(self.steer - 1)

    def all_stop(self):
        self._cancel_gear_change()
        self.parked = True
        self.set_speed(0)

    def _cancel_gear_change(self):
        self.pending_gear, self._resume = None, False

    def straighten(self):
        self._straighten_in = None
        self.set_steer(0)

    def request_stop(self):
        """End run(): it stops the motors and straightens the wheels."""
        self._stop.set()

    def set_speed(self, level):
        """Jump straight to a speed level (clamped to the range). Held at 0
        while the front sensor is down."""
        if not car_control.sensor_ok():
            level = 0
        self.speed = max(-SPEED_LEVELS, min(SPEED_LEVELS, level))

    def set_steer(self, level):
        """Jump straight to a steering level (clamped to the range)."""
        self.steer = max(-STEER_LEVELS, min(STEER_LEVELS, level))

    # ---- the send loop ------------------------------------------------------
    async def run(self):
        print("Manual control engaged.")
        last_feed = 0.0
        # Ticks run on a fixed schedule, so a slow one doesn't delay the rest.
        next_tick = rate_since = time.monotonic()
        ticks, longest = 0, 0.0
        readings = car_control.sensor_stats["readings"]
        try:
            while not self._stop.is_set():
                started = time.monotonic()
                async with self._link:
                    self._safety_stops()
                    self._step_gear_change()
                    self._check_idle()           # this tick's row shows it
                    pwm = speed_pwm(self.speed)
                    target = int(steer_target(steer_frac(self.steer)))
                    brake = DRIVE_BRAKE if self.speed == 0 else 0
                    await send(self.client, self.char, motor_ext_packet(
                        {DRIVE_PORT: pwm, STEER_PORT: target}, brake=brake))
                    self._tick(pwm, target, brake)
                    now = time.time()
                    if now - last_feed > WATCHDOG_FEED:
                        await feed_watchdog(self.client, self.char)
                        last_feed = now

                now = time.monotonic()
                ticks, longest = ticks + 1, max(longest, now - started)
                if now - rate_since >= RATE_LOG_S:
                    new = car_control.sensor_stats["readings"]
                    print(f"  manual loop: {ticks / (now - rate_since):.1f} Hz "
                          f"(longest tick {longest * 1000:.0f} ms); front sensor: "
                          f"{(new - readings) / (now - rate_since):.1f} readings/s")
                    rate_since, ticks, longest, readings = now, 0, 0.0, new

                # If a tick overran, carry on from now rather than catch up.
                next_tick = max(next_tick + 1 / LOOP_HZ, now)
                try:
                    await asyncio.wait_for(self._stop.wait(), next_tick - now)
                except asyncio.TimeoutError:
                    pass
        except ConnectionError as e:
            print(f"\nManual control aborted: {e}")
        finally:
            self._stop.set()
            await car_control.stop_and_straighten(self.client, self.char)
            print("Manual control released.")

    def _tick(self, pwm, target, brake):
        """Hand the tick to on_tick; a failure there never stops the driving."""
        if self.on_tick is None:
            return
        try:
            self.on_tick(self, pwm, target, brake)
        except Exception as e:
            print(f"  [!] on_tick failed, no longer called: {e!r}")
            self.on_tick = None

    def _step_gear_change(self):
        """Take the next step of a gear change, at most one plain command per
        tick: on the move "slower" every GEAR_RAMP_STEP_S down to 0, wait
        (braked) for the car to stop, switch gear; then, after any switch,
        straighten the wheels (if they aren't) and, if it was on the move,
        "faster" to throttle 1. Called with the speed already safety-checked."""
        if self.pending_gear is None and not self._resume and self._straighten_in is None:
            return
        before = (self.speed, self.steer, self.gear)
        if self._straighten_in is not None:         # after a gear switch
            self._straighten_in -= 1
            if self._straighten_in > 0:
                return
            self._straighten_in = None
            if self.steer != 0:
                self.set_steer(0)
                self._auto("STRAIGHT", before)
                return
        if self.pending_gear is None and not self._resume:
            return                                  # a switch made while stopped
        if not car_control.sensor_ok():
            self._cancel_gear_change()              # never move off without it
            return
        if self._resume:
            self._resume = False
            self.set_speed(self.gear)               # throttle 1, new direction
            self._auto("FASTER", before)
            return
        now = time.monotonic()
        if self.speed != 0:
            if now >= self._next_ramp:
                self.set_speed(self.gear * (abs(self.speed) - 1))
                self._next_ramp = now + GEAR_RAMP_STEP_S
                self._auto("SLOWER", before)
            return
        if not self.stopped():
            return                                  # still rolling; braked
        self.gear, self.pending_gear = self.pending_gear, None
        self._resume, self._straighten_in = True, 1
        self._auto(f"GEAR_{gear_name(self.gear)}", before)

    def _auto(self, event, before):
        if self.on_auto_command is not None:
            self.on_auto_command(event, before)

    def _check_idle(self):
        """Release control (end run() after this tick) once the car has been
        stopped, with no driving command, for IDLE_RELEASE_S."""
        vel = car_control.drive_vel()
        now = time.monotonic()
        if self.speed != 0 or (vel is not None and abs(vel) >= STALL_VEL):
            self.last_active = now
        elif now - self.last_active >= IDLE_RELEASE_S and not self._stop.is_set():
            print(f"  idle for {IDLE_RELEASE_S:.0f} s -> releasing control")
            if self.on_idle is not None:
                self.on_idle(IDLE_RELEASE_S)
            self._stop.set()

    def _safety_stops(self):
        if self.speed != 0 and not car_control.sensor_ok():
            self._safety_stop(f"front sensor down ({car_control.sensor_down_reason()})")
        if self.speed != 0 and time.time() - self.last_heard > DEADMAN_S:
            self._safety_stop(f"no word from the page for {DEADMAN_S:.0f} s")
        if self.speed > 0:
            d = car_control.read_distance()
            vel = car_control.drive_vel()
            limit = stop_distance(vel)
            if d is not None and d <= limit:
                self._safety_stop(f"front sensor {d} mm (limit {limit} mm "
                                  f"at vel {vel})")
        pwm, vel = speed_pwm(self.speed), car_control.drive_vel()
        if self._stall.update(pwm, vel):
            if self.on_stall is not None:
                self.on_stall(pwm, vel)
            self._safety_stop("drive stalled")

    def _safety_stop(self, reason):
        """Cut the drive (speed 0, so it's braked)."""
        print(f"    ! {reason} -> manual stop")
        speed = self.speed
        self._cancel_gear_change()     # never move off again on its own
        self.parked = True
        self.set_speed(0)
        if self.on_safety_stop is not None:
            self.on_safety_stop(reason, speed)

    async def recenter(self):
        """Re-calibrate the steering (as POST /recenter does) without ending
        manual control. Drive and steering targets go back to zero. Returns
        True if homing succeeded; raises ConnectionError if the link is lost.

        The wheels are straightened first (as a mission does when it ends):
        re-homing from full lock starts the probe against a stop."""
        async with self._link:
            self.set_speed(0)
            self.set_steer(0)
            await send(self.client, self.char, motor_packet({}))   # all stop
            await car_control.servo_to(self.client, self.char, steer_target(0.0))
            self.homing = True
            try:
                return await car_control.home_steering(self.client, self.char,
                                                       full=True)
            finally:
                self.homing = False

    def state(self):
        return {"speed_level": self.speed, "speed_pwm": speed_pwm(self.speed),
                "target_speed_ms": expected_speed_ms(self.speed),
                "steer_level": self.steer, "gear": gear_name(self.gear),
                "parked": self.parked,
                "gear_pending": (gear_name(self.pending_gear)
                                 if self.pending_gear is not None else None)}


def gear_name(gear):
    return "D" if gear == DRIVE else "R"


def _port(values, port):
    return values[port - 1] if len(values) >= port else None


def telemetry(connected):
    """What the brick and sensor last reported, for showing to the user. The
    brick fields are None when not connected (the last report would be stale)."""
    s = car_control.latest_status if connected else {}
    vbat = s.get("vbat")
    drive_a = _port(s.get("currents", []), DRIVE_PORT)
    steer_a = _port(s.get("currents", []), STEER_PORT)
    pos = _port(s.get("pos", []), STEER_PORT)
    vel = _port(s.get("vel", []), DRIVE_PORT)
    cal = car_control.steer_cal
    lock = None if pos is None else cal["lock_right"] if pos >= cal["center"] else cal["lock_left"]
    mm = car_control.read_distance()
    sensor_ok = car_control.sensor_ok()
    return {
        "drive": {
            "vel": vel,                                     # brick's raw units
            "speed_ms": None if vel is None else speed_ms(vel),   # estimate
            "current_a": drive_a,
            "power_w": round(vbat * drive_a, 1) if None not in (vbat, drive_a) else None,
        },
        "steer": {
            "pos_deg": pos,
            "abs_deg": _port(s.get("abs_pos", []), STEER_PORT),   # -180..179, absolute
            "type": _port(s.get("type", []), STEER_PORT),         # motor type ID
            # Actual angle as a fraction of the usable lock (-1 left .. +1 right).
            "actual_frac": round((pos - cal["center"]) / lock, 2) if pos is not None and lock else None,
            "current_a": steer_a,
            "trim_deg": car_control.steer_trim(),    # straight ahead vs. midpoint
        },
        "battery": {
            "vbat": vbat, "temp_c": s.get("temp"), "error": s.get("error"),
            # From the status flags: "empty" (motors disabled) / "low" /
            # "medium" / "full", USB cable in, charging, and charge current.
            "level": (car_control.BATTERY_LEVELS[car_control.battery["level"]]
                      if connected and car_control.battery["level"] is not None else None),
            "usb": car_control.battery["usb"] if connected else None,
            "charging": car_control.battery["charging"] if connected else None,
            "charge_ma": s.get("charge_ma"),
        },
        "accel_g": s.get("accel_g"),               # brick's accelerometer x, y, z
        "sensor": {
            "present": car_control.distance_sensor is not None,
            "ok": sensor_ok,               # False: down, and driving is blocked
            "down_reason": None if sensor_ok else car_control.sensor_down_reason(),
            "mm": mm,
            "trigger_mm": car_control.SENSOR_TRIGGER_MM,
            "blocked": mm is not None and mm <= car_control.SENSOR_TRIGGER_MM,
        },
    }
