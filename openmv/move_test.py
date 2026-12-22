# TEMPORARY fixed-sequence SPIN test (no vision, no ball, no PC).
#
# THIS RUN IS A MEASUREMENT SWEEP, NOT THE FINAL "ONE TURN".
# The only field number we have for the turn rate is a rough eyeball estimate
# ("about 60 degrees in 2500 ms", 2026-12-13), and an estimate is not good
# enough to dial in a revolution.  So this script does not try to be a
# revolution: it delivers PULSES short latches and YOU COUNT at which pulse the
# nose came back to where it started.  That count needs no protractor, no tape
# and no angle estimate:
#     pulses per revolution = the pulse number at which it came back round
# (at the rough estimate above, 1500 ms per pulse is ~36 deg, so the return
#  would land near pulse 10 of 12; much earlier means the car turns faster than
#  the estimate, much later - or never - means it turns slower.)
#
# FINISHING THE JOB (no re-deploy, the script does not change)
#   write /flash/spin.cfg (20 bytes; from Windows it is the I: drive):
#       pulses=<the number you counted>
#       ms=1500
#       gap=800
#   then one power-up turns exactly one revolution.  Keep ms FIXED and move only
#   pulses: the ramp at the start of every pulse is part of the measured unit,
#   so that unit only holds at one ms.  The BLUE flash count at start-up equals
#   the pulse count actually in use, so the file is visibly in effect with no PC.
#
# THE STOP COMMAND IS $WAKE!, NOT $TZ!  (measured on this car 2026-12-14)
#   Both project source trees give $TZ! and $WAKE! the same body
#   (ai_mode = 0; car_run(0,0,0,0); beep), but the image actually flashed on
#   this car is not built from those trees - it is the vendor Carbot-32.hex
#   (25552 B, no $WDG:/$ALIVE! strings, no source in this repo).  Measured on
#   the car, from the OpenMV as well as from the COM9 tap, twice per run and
#   once as the very first command after a mainboard reset:
#       $TZ!   -> no frame at all (0 bytes)      => the wheels were never told
#       $WAKE! -> the 62-byte neutral frame every time, repeats included
#   src/z_usart.c:404 zx_uart_send_str() writes one string to USART3 and USART1
#   only, and the wheel bus IS the USART3 line the OpenMV shares - so a frame
#   the OpenMV can read is a frame the four wheels were given.  A missing frame
#   is a missing stop, not just a missing echo.  The same silence from
#   $WDG:1! means this image has no serial deadman either, so NOTHING on the
#   mainboard will stop a latched command: only this script can.
#
# WHAT IT DOES, in order:
#   1. BLUE flashes PULSES times - count them, that IS the pulse count in use
#   2. quiet PAUSE_MS
#   3. per pulse: GREEN on and $ZZ! out at the same instant, hold for SPIN_MS
#      printing every TICK_MS, then green off and $WAKE! x3, then a gap
#   4. every pulse reports the frames the board put back on the bus:
#        stop frame - all four wheels reading P1500 means the stop was emitted
#        turn frame - a wheel frame whose 007 value is not 1500 means $ZZ! was
#                     emitted too.  REPORTED, NOT REQUIRED: measured 2026-12-14
#                     with USB-only power this image emits the stop frame but no
#                     motion frame at all, so the turn count is information and
#                     YOUR EYES are the turn evidence.
#      log line: MOVETEST PULSE <i>/<n> turn=<a> stop=<b>
#        every stop seen -> GREEN flashes 3x, then a slow RED blink
#        a stop missing  -> RED blinks FAST: go cut the power
#
# WHY PULSES AND NOT ONE LONG LATCH
#   an in-place mecanum turn is roller skid, torque far above a forward run,
#   which the project docs already record as stalling in the field.  One long
#   latch is the one thing worth avoiding, so every latch stays short - and this
#   script HARD CLAMPS it whatever spin.cfg says: ms <= 5000 per latch and
#   pulses*ms <= 20000 ms of total latched turn.
#
# WHY THIS BOARD DOES THE TIMING AT ALL
#   the mainboard is a compiled C program, not a library: it accepts command
#   strings, has no script layer, no notion of an angle and no stop timer.  Its
#   turn commands carry no duration, so a timed latch is the only way to ask for
#   a turn, and this MicroPython board is the only part of the car that can
#   count time.  movetest.on selects THIS file instead of the vision driver.
#
# SAFETY
#   - everything after each command lives in a try/finally that always sends
#     $WAKE! x3, because a dead process cannot stop a latched mainboard.
#   - printing during each pulse is NOT decoration: main.py's print hook checks
#     for a USB host every 30 prints and tries to stop the car if the cable goes
#     in.
#   - run it on >= 1.5 m of clear floor with the USB cable OUT.
#   - if the servos sound strained or the base gets hot, cut the power: in-place
#     mecanum rotation is the harshest thing this chassis does.

import pyb
import time

# 2026-12-16 SCHEME A: measured live with battery ON, the flashed mainboard
# ignores $QJ!/$HT!/$ZZ!/$YZ!/$ZPY!/$YPY!/$TZ! (0 B, wheels stay still) on both
# COM9 and UART3, while direct multi-servo bus frames {#...} (parse_action) and
# $WAKE! both mirror 62 B and drive/stop all four wheels.
# Wheel map (README 7.4): LF=007(+), RF=009(+), LR=006(+), RR=008(-).
# In-place turn left (CCW) at speed 150 -> (-150, +150, -150, +150):
SPIN_CMD = '{#007P1350T0000!#009P1650T0000!#006P1350T0000!#008P1350T0000!}'
# 2026-12-19: replacement STM32 board ignores $WAKE! (0 B), while direct 62 B
# neutral frame mirrors 62 B and stops all 4 wheels on both old and new boards.
STOP_CMD = '{#007P1500T0000!#009P1500T0000!#006P1500T0000!#008P1500T0000!}'
PULSES = 12             # MEASUREMENT SWEEP: 12 x 1500 ms = 18 s of latched turn
SPIN_MS = 1500          # one pulse; ~36 deg at the rough 2026-12-13 estimate
PULSE_GAP_MS = 800      # stop between pulses: makes each stop countable
TICK_MS = 50            # print cadence (drives main.py's cable watch)
BLUE_MS = 200
BLUE_GAP_MS = 200
PAUSE_MS = 2000         # quiet time after the flashes, before it moves
BLINK_MS = 250          # terminal slow blink = every stop was confirmed
FAST_MS = 80            # terminal fast blink = a frame was NOT confirmed
STOP_GAP_MS = 60
STOP_TRIES = 3
READ_MS = 400           # how long to collect each stop's frame

CFG_PATH = '/flash/spin.cfg'
CFG_MAX_MS = 5000       # never latch an in-place turn longer than this
CFG_MAX_PULSES = 20
CFG_MAX_TOTAL_MS = 20000   # ... and never for more than this in total

led_r = pyb.LED(1)
led_g = pyb.LED(2)
led_b = pyb.LED(3)
uart = pyb.UART(3, 115200)


def all_off():
    led_r.off()
    led_g.off()
    led_b.off()


def send2(cmd):
    # Twice, 20 ms apart.  A burst test showed the mainboard echoing only about
    # half of the frames it was sent, and these commands are latching: a repeat
    # is harmless, a dropped $ZZ! or $WAKE! is not.
    uart.write(cmd)
    time.sleep_ms(20)
    uart.write(cmd)


def collect(ms):
    # Accumulate whatever the mainboard puts on the bus.  Best effort only: a
    # failed read must never affect a stop that is already on the wire.
    txt = ''
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < ms:
        try:
            n = uart.any()
            if n:
                txt = txt + uart.read(n).decode('latin-1')
        except Exception:
            break              # silent-ok: evidence, not control
        time.sleep_ms(10)
    return txt


def turning_frame(txt):
    # Any #007P frame whose value is not 1500: the wheels were commanded to
    # move.  Deliberately speed-value independent so a different
    # CAR_VISION_SPEED in the flashed image cannot turn a real turn into a
    # false failure, and it scans past neutral copies in the same window.
    i = txt.find('#007P')
    while i >= 0:
        v = txt[i + 5:i + 9]
        if len(v) == 4 and v.isdigit() and v != '1500':
            return True
        i = txt.find('#007P', i + 1)
    return False


def neutral_frame(txt):
    # All four wheels at P1500 is the neutral/stop frame car_run(0,0,0,0) sends.
    return (('#007P1500' in txt) and ('#009P1500' in txt)
            and ('#006P1500' in txt) and ('#008P1500' in txt))


def read_cfg():
    # Missing file -> no overrides.  Every failure mode here leaves the built-in
    # constants standing, because a typo in a 20-byte text file must not be able
    # to make the car do something unexpected.
    out = {}
    try:
        f = open(CFG_PATH, 'r')
    except Exception:
        return out             # silent-ok: no config file is the normal case
    try:
        for ln in f:
            ln = ln.strip()
            if (not ln) or ln.startswith('#'):
                continue
            if '=' not in ln:
                continue
            key, val = ln.split('=', 1)
            try:
                out[key.strip().lower()] = int(val.strip())
            except Exception:
                continue       # silent-ok: keep the built-in for this key
    except Exception:
        return out             # silent-ok: a bad read must not stop the test
    try:
        f.close()
    except Exception:
        pass                   # silent-ok: already closed or gone
    return out


cfg = read_cfg()
pulses = int(cfg.get('pulses', PULSES))
spin_ms = int(cfg.get('ms', SPIN_MS))
pulse_gap = int(cfg.get('gap', PULSE_GAP_MS))
if pulses < 1:
    pulses = 1
if pulses > CFG_MAX_PULSES:
    pulses = CFG_MAX_PULSES
if spin_ms < 300:
    spin_ms = 300
if spin_ms > CFG_MAX_MS:
    spin_ms = CFG_MAX_MS
if pulse_gap < 0:
    pulse_gap = 0
if pulse_gap > 3000:
    pulse_gap = 3000
while pulses > 1 and pulses * spin_ms > CFG_MAX_TOTAL_MS:
    pulses -= 1

all_off()
print('MOVETEST SPIN pulses=%d ms=%d gap=%d cfg_keys=%d'
      % (pulses, spin_ms, pulse_gap, len(cfg)))
print('MOVETEST STOPCMD %s' % STOP_CMD)

for _ in range(pulses):
    led_b.on()
    time.sleep_ms(BLUE_MS)
    led_b.off()
    time.sleep_ms(BLUE_GAP_MS)

time.sleep_ms(PAUSE_MS)

turns = 0
stops = 0
for i in range(pulses):
    collect(60)                # drop any straggler from the previous pulse
    t0 = 0
    turn_txt = ''
    try:
        led_g.on()
        send2(SPIN_CMD)        # green on and the command out, same instant
        t0 = time.ticks_ms()
        print('MOVETEST START %d/%d t=%d ms' % (i + 1, pulses, t0))
        while time.ticks_diff(time.ticks_ms(), t0) < spin_ms:
            turn_txt = turn_txt + collect(TICK_MS)
            print('MOVETEST spin %d' % time.ticks_diff(time.ticks_ms(), t0))
    finally:
        # The stop is safety critical and must go out even if the loop died.
        led_g.off()
        for _ in range(STOP_TRIES):
            uart.write(STOP_CMD)
            time.sleep_ms(STOP_GAP_MS)
        print('MOVETEST STOP %d after %d ms'
              % (i + 1, time.ticks_diff(time.ticks_ms(), t0)))
    echo = collect(READ_MS)
    turn_ok = turning_frame(turn_txt + echo)
    stop_ok = neutral_frame(echo)
    if turn_ok:
        turns += 1
    if stop_ok:
        stops += 1
    print('MOVETEST PULSE %d/%d turn=%d stop=%d' % (i + 1, pulses, turns, stops))
    if i + 1 < pulses:
        time.sleep_ms(pulse_gap)

all_ok = (stops == pulses)
if turns < pulses:
    print('MOVETEST NOTE turn frame %d/%d - image may not mirror motion frames'
          % (turns, pulses))
if all_ok:
    print('MOVETEST CONFIRMED %d/%d stops (turns %d/%d)'
          % (stops, pulses, turns, pulses))
    for _ in range(3):
        led_g.on()
        time.sleep_ms(BLUE_MS)
        led_g.off()
        time.sleep_ms(BLUE_GAP_MS)
    blink_gap = BLINK_MS
else:
    print('MOVETEST UNCONFIRMED stops=%d/%d turns=%d/%d - CUT THE POWER'
          % (stops, pulses, turns, pulses))
    blink_gap = FAST_MS

while True:                    # terminal blink: the run is over, power off
    led_r.on()
    time.sleep_ms(blink_gap)
    led_r.off()
    time.sleep_ms(blink_gap)
