# Edison drops - ripple engine, v6 for the SMALL drop: 14.6 in disc + printed wall, 298 lights,
# steady clock, 4 am restart over Wi-Fi. Same engine as the first drop's v6; only the light layout differs.
# CircuitPython on ESP32-S3, 12mm WS2811 domes.
# Pixel order follows the engraving: disc rings 1 (7) ... 5 (36) = lights 0-105, inner to outer,
# then the wall's four rows of 48, bottom row first: 106-153, 154-201, 202-249, 250-297.
# Each wall row starts at the "WALL STARTS HERE" mark by the disc's TOP bolt hole and runs the same way as the disc numbers.
# A ripple travels along the surface: across the disc, then up the wall.
#
# Two states blended by one number, ENERGY (0..1):
#   idle    - slow, dim, muted blue/green ripples every several seconds
#   excited - fast, bright, warm ripples several times a second
# A VL53L1X looking down raises energy quickly when someone is underneath (closer = higher);
# energy decays slowly after they leave, so the piece calms down over a few seconds.
#
# v5: why the clock changed. time.monotonic() is a small decimal number on this board, and the longer the
# board has been on, the coarser it gets: after a day it only changes 32 times a second, after a week
# 4 times a second, after two weeks twice a second, so the ripples move in jerks. This version asks for the
# time as a whole number (time.monotonic_ns) and only ever works with the gap since the last frame,
# so it runs the same on day 30 as in the first minute.
#
# v6: if settings.toml puts the board on Wi-Fi, it asks a time server for the time at start-up and restarts
# itself once a day at RESTART_AT_HOUR. No extra library is needed for that. Without Wi-Fi it just keeps running.

import time, math, random
import board, neopixel, microcontroller, supervisor

# ---------------------------------------------------------------- knobs
PIN            = board.GPIO15
# pixels per ring, inner -> outer. The first DISC_RINGS entries are the disc, the rest are the wall rows.
# To test the disc alone (106 lights), trim both lists back to five entries.
RINGS          = [7, 14, 21, 28, 36, 48, 48, 48, 48]
DISC_RINGS     = 5
# distance of each ring from the centre, in inches, measured along the surface (across the disc, then up the wall:
# the wall starts 7.3 in out, its rows sit 0.6, 1.8, 2.9 and 4.1 in up the outside of it)
RADII          = [1.2, 2.4, 3.6, 4.8, 6.0, 7.9, 9.1, 10.2, 11.4]
# the wall's first light sits half a step clockwise of the disc's light 0.
# Only the ripple wobble uses this; 0 would be fine too.
SKIRT_TURN     = 0.5
BRIGHTNESS     = 0.7

#              spawn gap (s)   speed (in/s)   amp   hue range        sat   background level
IDLE    = dict(spawn=(4.0, 8.0), speed=(1.0, 1.6), amp=0.45, hue=(0.40, 0.62), sat=0.65, bg=(0.10, 0.20))
EXCITED = dict(spawn=(0.3, 0.6), speed=(3.5, 6.0), amp=1.00, hue=(0.85, 1.15), sat=0.95, bg=(0.18, 0.32))
# hue: 0 red, 0.08 orange, 0.17 yellow, 0.33 green, 0.5 cyan, 0.66 blue, 0.83 magenta (wraps at 1)

ENERGY_RISE    = 3.0                       # per second, when someone is there
ENERGY_FALL    = 0.3                       # per second, after they leave (~3 s back to idle)
PRESENCE_HOLD  = 0.7                       # s to keep "present" between sensor readings

FRONT_WIDTH    = 1.3                       # inches, leading edge of the wave
TAIL_WIDTH     = 3.5                       # inches, trailing fade
WOBBLE         = 0.35                      # inches of ring wobble
FADE           = 0.25                      # how much a wave dims by the time it reaches the edge
BG_HUE_DRIFT   = 0.01                      # idle background hue wander, cycles per second

USE_SENSOR     = True
SDA_PIN        = board.GPIO4               # STEMMA QT cable: blue = SDA, yellow = SCL, red = 3V3, black = GND
SCL_PIN        = board.GPIO5
TRIGGER_MARGIN = 40                        # cm closer than the floor counts as a person
MIN_FLOOR_CM   = 60                        # a startup reading under this means the sensor is blocked
FLOOR_CM       = 200                       # fallback floor distance when the startup reading is rejected

# keeping it running unattended
RESTART_AT_HOUR  = 4                       # restart once a day at this hour, local time, 24-hour clock (4 = 4 am).
                                           # Needs Wi-Fi to learn the time. None = never
UTC_OFFSET       = -5                      # your winter clock compared with UTC: Boston is -5
US_DST           = True                    # add the summer hour by the US rule (2nd Sunday of March to 1st Sunday of November)
NTP_SERVER       = "pool.ntp.org"          # time server; change it if the campus network only allows its own
RESTART_FALLBACK_HOURS = 0                 # if the time could NOT be fetched: restart after this many hours, once the
RESTART_QUIET    = 10                      # room has been empty this many minutes. 0 = don't restart without a clock
RESTART_ON_ERROR = True                    # if something unexpected stops the program, restart after 5 s
                                           # (otherwise the lights freeze on the last frame until someone unplugs it)
# No restart happens while the board's USB is plugged into a computer, so editing works as usual.

# ---------------------------------------------------------------- setup
N = sum(RINGS)                             # 298
MAX_R = RADII[-1]
pixels = neopixel.NeoPixel(PIN, N, brightness=BRIGHTNESS, auto_write=False)

radius, angle, phase = [], [], []
for ring, count in enumerate(RINGS):
    r = RADII[ring]
    turn = SKIRT_TURN if ring >= DISC_RINGS else 0
    for k in range(count):
        radius.append(r)
        angle.append(2 * math.pi * (k + turn) / count)
        phase.append(random.uniform(0, 2 * math.pi))

def hsv(h, s, v):
    """h,s,v in 0..1 -> (r,g,b) floats 0..1"""
    h = (h % 1.0) * 6.0
    i = int(h); f = h - i
    p = v * (1 - s); q = v * (1 - s * f); t = v * (1 - s * (1 - f))
    if i == 0: return v, t, p
    if i == 1: return q, v, p
    if i == 2: return p, v, t
    if i == 3: return p, q, v
    if i == 4: return t, p, v
    return v, p, q

def mix(a, b, e):
    return a + (b - a) * e

def mix_range(ra, rb, e, u):
    """pick a point u (0..1) inside range ra, inside range rb, and blend by e"""
    return mix(ra[0] + u * (ra[1] - ra[0]), rb[0] + u * (rb[1] - rb[0]), e)

# ---------------------------------------------------------------- sensor (optional)
tof, floor_cm = None, None
if USE_SENSOR:
    try:
        import busio, adafruit_vl53l1x
        tof = adafruit_vl53l1x.VL53L1X(busio.I2C(SCL_PIN, SDA_PIN))
        tof.distance_mode = 2          # long range
        tof.timing_budget = 100
        tof.start_ranging()
        samples, t_end = [], time.monotonic_ns() + 2000000000
        while time.monotonic_ns() < t_end:
            if tof.data_ready:
                d = tof.distance
                tof.clear_interrupt()
                if d: samples.append(d)
        if samples:
            samples.sort()
            floor_cm = samples[len(samples) // 2]
        if floor_cm is None or floor_cm < MIN_FLOOR_CM:
            print("sensor sees", floor_cm, "cm at startup (blocked, or disc is on the bench); using FLOOR_CM =", FLOOR_CM)
            floor_cm = FLOOR_CM
        print("sensor ok, floor at", floor_cm, "cm; person when closer than", floor_cm - TRIGGER_MARGIN, "cm")
    except Exception as e:
        print("no sensor:", e)
        tof = None

# ---------------------------------------------------------------- time of day (only if Wi-Fi is set up)
def _days(y, m, d):
    """days from 1970-01-01 to the given date"""
    if m <= 2: y -= 1
    era = y // 400
    yoe = y - era * 400
    doy = (153 * (m + (-3 if m > 2 else 9)) + 2) // 5 + d - 1
    return era * 146097 + yoe * 365 + yoe // 4 - yoe // 100 + doy - 719468

def _year(days):
    """the year a day count (from 1970-01-01) falls in"""
    z = days + 719468
    era = z // 146097
    doe = z - era * 146097
    yoe = (doe - doe // 1460 + doe // 36524 - doe // 146096) // 365
    doy = doe - (365 * yoe + yoe // 4 - yoe // 100)
    return yoe + era * 400 + (1 if (5 * doy + 2) // 153 >= 10 else 0)

def local_offset_s(utc):
    """seconds to add to UTC to get the local clock, summer hour included"""
    off = UTC_OFFSET * 3600
    if US_DST:
        y = _year(utc // 86400)
        mar1, nov1 = _days(y, 3, 1), _days(y, 11, 1)          # (day + 4) % 7 gives the weekday, 0 = Sunday
        start = (mar1 + (7 - (mar1 + 4) % 7) % 7 + 7) * 86400 + (2 - UTC_OFFSET) * 3600   # 2nd Sunday of March, 2 am
        end = (nov1 + (7 - (nov1 + 4) % 7) % 7) * 86400 + (1 - UTC_OFFSET) * 3600         # 1st Sunday of November, 2 am
        if start <= utc < end:
            off += 3600
    return off

def fetch_utc():
    """ask a time server what time it is. Returns seconds since 1970 (UTC), or None if there is no network."""
    try:
        import os, wifi, socketpool, struct
        if not wifi.radio.ipv4_address:                        # settings.toml normally connects before this runs
            ssid = os.getenv("CIRCUITPY_WIFI_SSID")
            if not ssid:
                return None
            wifi.radio.enabled = True                          # CircuitPython switches the radio off if its own try failed
            wifi.radio.connect(ssid, os.getenv("CIRCUITPY_WIFI_PASSWORD") or "", timeout=8)
        print("Wi-Fi ok, address", wifi.radio.ipv4_address)
        pool = socketpool.SocketPool(wifi.radio)
        addr = pool.getaddrinfo(NTP_SERVER, 123)[0][4]
        for attempt in range(2):
            try:
                pkt = bytearray(48)
                pkt[0] = 0x23                                  # "what time is it?" (NTP version 4, client)
                with pool.socket(pool.AF_INET, pool.SOCK_DGRAM) as sock:
                    sock.settimeout(3)
                    sock.sendto(pkt, addr)
                    sock.recv_into(pkt)
                secs = struct.unpack_from("!I", pkt, 40)[0]    # seconds since 1900
                if secs:
                    return secs - 2208988800
            except OSError:
                pass
        print("time server did not answer:", NTP_SERVER)
    except Exception as e:
        print("no Wi-Fi time:", repr(e))
    return None

restart_due_ns = None                      # the moment (on the board's own stopwatch) of the next daily restart
if RESTART_AT_HOUR is not None:
    utc = fetch_utc()
    if utc:
        local = utc + local_offset_s(utc)
        second_of_day = local % 86400
        wait = (RESTART_AT_HOUR * 3600 - second_of_day) % 86400
        if wait < 300:
            wait += 86400
        restart_due_ns = time.monotonic_ns() + wait * 1000000000
        print("local time %02d:%02d, daily restart at %02d:00, in %dh%02dm" % (
            second_of_day // 3600, (second_of_day // 60) % 60, RESTART_AT_HOUR, wait // 3600, (wait // 60) % 60))
    else:
        print("no clock: daily restart is", "off" if not RESTART_FALLBACK_HOURS else "after %d h when quiet" % RESTART_FALLBACK_HOURS)

# ---------------------------------------------------------------- the show
TWO_PI = 2 * math.pi

def main():
    # everything the loop touches is a local name here, which CircuitPython reads faster than a global
    sensor = tof
    px, rad, ang, ph = pixels, radius, angle, phase
    sin = math.sin
    ripples = []                           # each ripple: [age (s), speed, amp, (r,g,b), wobble_lobes, wobble_phase]
    energy = 0.0
    person_target, closeness = 0.0, 0.0
    since_seen = 1000.0                    # seconds since the sensor last saw someone
    since_spawn, spawn_u = 1000.0, random.random()
    since_report = 0.0
    shimmer = hue_phase = 0.0              # background twinkle and hue wander, kept between 0 and 2*pi
    frames, fps_time = 0, 0.0
    sensor_errors = 0
    start_ns = last_ns = time.monotonic_ns()
    due_ns = restart_due_ns

    while True:
        now_ns = time.monotonic_ns()
        dt = (now_ns - last_ns) * 1e-9     # seconds since the last frame: always a small, exact number
        last_ns = now_ns
        if dt > 0.5: dt = 0.5

        # ---- sensor -> energy
        if sensor:
            try:
                if sensor.data_ready:
                    d = sensor.distance
                    sensor.clear_interrupt()
                    person = bool(d and floor_cm and d < floor_cm - TRIGGER_MARGIN)
                    if person:
                        closeness = min(1.0, max(0.0, (floor_cm - d) / floor_cm))   # 0 at floor .. 1 at sensor
                        person_target = 0.5 + 0.5 * closeness
                        since_seen = 0.0
                    if since_report > 1.0:
                        print("dist", d, "cm ", "PERSON closeness %.2f" % closeness if person else "idle", " energy %.2f" % energy)
                        since_report = 0.0
                sensor_errors = 0
            except OSError as e:           # a hiccup on the sensor cable: skip this reading, carry on
                sensor_errors += 1
                if sensor_errors == 200:
                    raise RuntimeError("sensor stopped answering: " + repr(e))
        since_report += dt
        if since_seen < PRESENCE_HOLD:
            energy += (person_target - energy) * min(1.0, ENERGY_RISE * dt)
        else:
            energy = max(0.0, energy - ENERGY_FALL * dt)
            closeness = 0.0
        if since_seen < 100000.0: since_seen += dt

        # ---- spawn: the gap shrinks as energy rises, so a newcomer gets a quick response
        gap = 1.0 / mix_range((1 / IDLE["spawn"][1], 1 / IDLE["spawn"][0]),
                              (1 / EXCITED["spawn"][1], 1 / EXCITED["spawn"][0]), energy, spawn_u)
        since_spawn += dt
        if since_spawn >= gap:
            hue = mix_range(IDLE["hue"], EXCITED["hue"], energy, random.random())
            sat = mix(IDLE["sat"], EXCITED["sat"], energy)
            amp = mix(IDLE["amp"], EXCITED["amp"], energy)
            speed = mix_range(IDLE["speed"], EXCITED["speed"], energy, random.random())
            speed *= 1.0 + 0.5 * closeness                      # a raised hand throws a faster ripple
            ripples.append([0.0, speed, amp, hsv(hue, sat, 1.0),
                            random.choice((2, 3, 4)), random.uniform(0, TWO_PI)])
            since_spawn, spawn_u = 0.0, random.random()

        # ---- per-frame ripple state: age every ripple, drop the ones whose tail has left the rim
        live, keep = [], []
        for rp in ripples:
            rr = rp[1] * rp[0]
            if rr - TAIL_WIDTH < MAX_R + 0.5:
                fade = max(0.0, 1.0 - FADE * rr / MAX_R)
                live.append((rr, rp[2] * fade, rp[3], rp[4], rp[5]))
                rp[0] += dt
                keep.append(rp)
        ripples = keep

        # ---- background: muted blue-green wander at idle, warms and brightens with energy
        shimmer = (shimmer + 0.5 * dt) % TWO_PI
        hue_phase = (hue_phase + TWO_PI * BG_HUE_DRIFT * dt) % TWO_PI
        idle_hue = 0.51 + 0.11 * sin(hue_phase)
        bg_hue = mix(idle_hue, 0.95, energy)
        bgr, bgg, bgb = hsv(bg_hue, mix(IDLE["sat"], EXCITED["sat"], energy), 1.0)
        lo = mix(IDLE["bg"][0], EXCITED["bg"][0], energy)
        half_span = 0.5 * (mix(IDLE["bg"][1], EXCITED["bg"][1], energy) - lo)
        front, tail, wob = FRONT_WIDTH, TAIL_WIDTH, WOBBLE

        for i in range(N):
            bg = lo + half_span * (1 + sin(shimmer + ph[i]))
            r, g, b = bgr * bg, bgg * bg, bgb * bg
            pr, pa = rad[i], ang[i]
            for rr, amp, col, lobes, wph in live:
                d = pr - (rr + wob * sin(lobes * pa + wph))
                if d > 0:
                    if d < front:
                        w = 1 - d / front
                    else:
                        continue
                else:
                    if -d < tail:
                        w = 1 + d / tail
                    else:
                        continue
                w *= amp
                r += col[0] * w; g += col[1] * w; b += col[2] * w
            if r > 1: r = 1.0
            if g > 1: g = 1.0
            if b > 1: b = 1.0
            px[i] = (int(255 * r * r), int(255 * g * g), int(255 * b * b))
        px.show()

        # ---- every 5 seconds: report, and take the daily restart if the room is quiet
        frames += 1
        fps_time += dt
        if fps_time > 5:
            up_s = (now_ns - start_ns) // 1000000000
            print("fps", round(frames / fps_time, 1), "ripples", len(live), "energy", round(energy, 2),
                  "up %dh%02dm" % (up_s // 3600, (up_s // 60) % 60))
            frames, fps_time = 0, 0.0
            if not supervisor.runtime.usb_connected:
                if due_ns is not None:
                    if now_ns >= due_ns:
                        if now_ns - due_ns > 3600000000000:       # missed it by over an hour (USB was plugged in,
                            due_ns += 86400000000000              # or someone stayed underneath): wait for tomorrow
                        elif since_seen > 60:
                            print("daily restart")
                            microcontroller.reset()
                elif RESTART_FALLBACK_HOURS and up_s > RESTART_FALLBACK_HOURS * 3600 and since_seen > RESTART_QUIET * 60:
                    print("restart without a clock (quiet for", RESTART_QUIET, "min)")
                    microcontroller.reset()

try:
    main()
except Exception as e:                     # Ctrl-C in the serial console still stops it normally
    print("stopped by an error:", repr(e))
    if not RESTART_ON_ERROR or supervisor.runtime.usb_connected:
        raise
    print("restarting in 5 s")
    time.sleep(5)
    microcontroller.reset()