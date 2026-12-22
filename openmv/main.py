# main.py -- AUTO-START ENTRY POINT for the ball-collecting car.
#
# MicroPython runs ONLY this filename by itself at power-on, so this is what
# makes the chain work with NO PC AND NO USB: the board powers the OpenMV,
# the OpenMV runs the detector, the detector's commands go out on UART3 to
# the mainboard, the mainboard turns the wheels.
#
# WHY THIS DOES NOT BREAK PROJECT RULE 3.1 (never name a board script
# main.py): that rule exists for exactly ONE reason - a script that keeps
# PRINTING swamps USB, the IDE can never finish its handshake, and the board
# becomes 'permanently unable to connect'.  This file deletes the cause:
# builtins.print is replaced BEFORE the algorithm is loaded, and in field
# operation nothing is written to USB at all.
#
# WHY builtins.print AND NOT sys.stdout: on this MicroPython build sys has
# no stdout attribute at all (verified: AttributeError on the board).  The
# demo routes every log line through print (say = print), so rebinding the
# builtin is both sufficient and the only portable hook.
#
# WHY THE REPL SURVIVES: unlike os.dupterm(None), replacing print leaves the
# REPL and its interrupt path completely intact, so the IDE can connect at
# any time and Ctrl-C stops the loop normally.
#
# CRITICAL: print IS RESTORED ON THE WAY OUT.  The first version of this
# file did not, and that is a trap: after Ctrl-C the REPL stays alive but
# every print() in it is still a no-op, so the board looks dead and even
# tracebacks vanish.  Cost one debugging round on 2026-11-23.
#
# UART3 is a SEPARATE PERIPHERAL and is never touched, so motor commands go
# out exactly as before.
#
# ---------------------------------------------------------------------------
# 2026-11-23, SECOND VERSION - written for the UNTETHERED field run.  The
# user's USB cable cannot reach the test area, so the run happens with every
# cable pulled.  That changes two things, and both are why this file is
# longer than it was:
#
# 1. THE LOG CANNOT GO TO USB.  Every line is now APPENDED to /flash/run.log,
#    and read back later over the REPL when the cable is plugged in again.
#    (The Windows 'I:' drive view is one-way: files the board creates are not
#    visible there.  Reading them back has to go through the board.)
#    verbose.on no longer decides whether a log exists - it only decides
#    whether the same lines are ALSO echoed to USB, and that can only happen
#    in a tethered session, which is exactly when it is wanted.
#
# 2. PLUGGING THE CABLE BACK IN MUST NOT START THE CAR.  Opening COM7 resets
#    the board, so a reset has to be recognisable as 'a human is debugging'.
#    It is: if a USB host is connected, this file REFUSES to run the app.
#    Measured on this board: pyb.USB_VCP().isconnected() is True while the PC
#    holds the port; with the cable out there is no host at all.  A 2 s poll
#    at boot covers the moment right after a reset, when the host may not have
#    re-attached yet.  The LED blinks 3 slow pulses when it refuses, so the
#    car is not silently dead.
#
#    => cable in  = debug session, the car does not move.
#    => cable out = field run, the car drives.
#    There is no flag file to remember: power-cycling with the cable out IS a
#    fresh run.  (A power cycle WITH the cable in deliberately does nothing.)
#
# RECOVERY: open the IDE, connect, Ctrl-C, then delete or rename
# /flash/main.py for a clean boot.  A plain copy of the previous version is
# kept on the board as /flash/main.py.off.
#
# PURE ASCII, LF, no BOM.  Deploy by BYTE-LEVEL copy (project rule 3.2).

import builtins
import os
import sys
import time

BOARD_DIR = '/flash'
APP = BOARD_DIR + '/pingpong_pid_drive.py'
# 2026-12-06: a TEMPORARY fixed-sequence motion test can take over the app slot.
# Create /flash/movetest.on and this launcher runs move_test.py instead of the
# vision driver - same USB gate, same log, same crash handler, so an isolated
# 'does the car move at all?' run can never surprise anyone at the bench.
MOVETEST_FLAG = 'movetest.on'
MOVETEST_APP = BOARD_DIR + '/move_test.py'
VERBOSE_FLAG = 'verbose.on'
FIELD_FLAG = 'field.on'       # deterministic field/debug switch.  Present == this
# board is a FIELD unit and may auto-drive.  Absent == never auto-drive, whatever
# the USB link happens to be doing.  Needed because pyb.USB_VCP().isconnected()
# turned out to report whether the PC has the PORT OPEN (DTR), not whether a cable
# is attached: MEASURED 2026-11-23 - after a reset with the host's port closed the
# board saw no host and started the app.  The agent removes this file for debug
# sessions and puts it back before handing the car over.
LOG_PATH = BOARD_DIR + '/run.log'
PREV_PATH = BOARD_DIR + '/run.prev.log'
LOG_MAX_BYTES = 32000         # rotate rather than grow without bound
USB_GRACE_MS = 6000           # how long to wait for a host to show up.  DO NOT shorten: see below.
# MEASURED 2026-11-23: 2 s was NOT enough.  A reset makes the board re-enumerate
# its USB, and Windows takes a few seconds to configure it again, so with a 2 s
# window the app STARTED while the PC cable was attached - exactly what must never
# happen.  Six seconds covers re-enumeration after any reset or power-on.
USB_WATCH_LINES = 30          # re-check for a host every N lines the APP prints,
# so a cable plugged in while the car is driving stops it instead of leaving it to
# run unattended.  The check is cheap and cannot fire without a real host: with no
# cable the board is not even enumerated.
LOG_MAX_LINES = 150           # RAM ring; a FIELD run writes NOTHING to /flash
# 2026-12-06: was 400.  A field boot could not read the 71 KB app and failed with
# an EMPTY error message (MemoryError prints as nothing); the ring is now ~13 KB
# instead of ~36 KB so the read, exec and camera buffers have more room.
# 2026-12-06: a field attempt ended in a power cut that destroyed the /flash root
# directory - 245 lost chains, every board file gone - and the board then booted
# with no app at all, so the car was silently dead.  The log is therefore written
# ONLY at a terminal event: app crash, app unreadable, stop-by-user, host
# appeared, or normal exit.  Nothing is written while the car is driving.
# 2026-12-13 (2): that sentence is now TRUE and ENFORCED in ONE place -
# _mover_latched().  Before this it was aspirational: _event_note() force-flushed
# on every colour transition and on FIRST MOTION CMD, both of which can land with
# a mover already latched.  Every field-run write now goes through the gate.
LOG_FLUSH_LINES = 12          # kept: only the tethered live path flushes sooner
LOG_FLUSH_MS = 60000          # FIELD run safety net: at most this stale.
# A field run's ring is RAM, so a power cut takes the evidence with it - which is
# how two field attempts became unfalsifiable.  The app's own print hook therefore
# flushes the NEW lines to /flash at most every LOG_FLUSH_MS, and ONLY in a field
# run: a tethered debug session still writes nothing while the app runs.
#
# 2026-12-13 (2): 10000 -> 60000 ms.  The net is now also gated so it can only
# fire with NO mover latched (see _mover_latched), but a parked car is exactly
# when the operator reaches for the power switch - so the residual exposure is
# cut 6x.  The stop transition is what actually carries the black box now, so
# this net is the belt to that pair of braces, not the primary evidence path.

_real_print = print
_verbose = [False]
_buf = []
_watch = [0]              # app lines logged since the last USB-host re-check
_rotated = [False]        # rotate on the first write of this boot, not at boot
_last_flush = [0]         # ticks_ms of the last timed FIELD flush
_field_run = [False]      # True only when the board decided to drive on its own
_seen = [None, None, 0]   # black-box state: colour text, cmd, motion stage
_primed = [False]         # the first STATE line only sets the baseline
_MOTION = ('$QJ!', '$HT!', '$ZZ!', '$YZ!', '$ZPY!', '$YPY!')   # latching movers


def _flag_present(name):
    # os.stat by NAME, never os.listdir.  2026-12-06: this board's /flash got a
    # directory entry that MicroPython cannot decode, so listdir raised
    # UnicodeError and EVERY flag looked absent - the board refused to run while
    # the files were all present and readable by name.  stat() looks the entry up
    # directly and is immune to that.
    try:
        os.stat(BOARD_DIR + '/' + name)
        return True
    except Exception:
        return False


def _usb_now():
    # One quick probe with no grace window, for use while the app is running.
    try:
        import pyb
        return bool(pyb.USB_VCP().isconnected())
    except Exception:
        return False              # silent-ok: no USB stack == no host


def _usb_connected():
    # True == a USB host is on the other end (a PC, or the IDE).  A reset that
    # comes from the PC opening the port must never move the car, so this is
    # asked first, with a grace window, and only the answer False lets the app
    # start.  A failure to query means there is no USB stack running, which
    # means no PC either.
    t0 = time.ticks_ms()
    tick = t0
    on = 0
    led = None
    try:
        import pyb
        led = pyb.LED(3)
    except Exception:
        led = None                # silent-ok: an LED is cosmetic here
    while True:
        try:
            import pyb
            if pyb.USB_VCP().isconnected():
                return True
        except Exception:
            return False          # silent-ok: no USB stack == no host
        if time.ticks_diff(time.ticks_ms(), t0) >= USB_GRACE_MS:
            return False
        if led is not None and time.ticks_diff(time.ticks_ms(), tick) >= 500:
            # Slow blue blink while deciding, so a field power-on does not look
            # like a dead board during the grace window.
            tick = time.ticks_ms()
            on = 0 if on else 1
            try:
                if on:
                    led.on()
                else:
                    led.off()
            except Exception:
                led = None        # silent-ok: the blink is cosmetic
        time.sleep_ms(100)


def _blink(n, ms):
    # A visible 'I am alive' pulse.  A failure here must never stop the car, so
    # it is swallowed on purpose.  # silent-ok
    try:
        import pyb
        led = pyb.LED(3)
        for _ in range(n):
            led.on()
            time.sleep_ms(ms)
            led.off()
            time.sleep_ms(ms)
    except Exception:
        pass


def _blink_fatal(code, rounds=8):
    # A REFUSAL that a person standing next to a silent car can read with no
    # cable and no PC: RED pulses, 'code' of them, then a pause, repeated.
    #   code 1 = /flash is unreadable (the filesystem is gone)
    #   code 2 = the app file is missing or unreadable (file level)
    #   code 3 = the app could not be read although /flash is fine (out of RAM)
    #   code 4 = the app CRASHED (the traceback is in run.log)
    # Blue is the normal boot/decision colour, so red cannot be mistaken for
    # 'I am working'.  2026-12-06: a destroyed filesystem made the car look
    # dead with no indication of why, which cost a whole acceptance round.
    try:
        import pyb
        led = pyb.LED(1)
    except Exception:
        return                # silent-ok: no LED to blink, nothing to do
    for _ in range(rounds):
        for _ in range(code):
            try:
                led.on()
                time.sleep_ms(120)
                led.off()
                time.sleep_ms(180)
            except Exception:
                return            # silent-ok: the blink is cosmetic
        try:
            time.sleep_ms(900)
        except Exception:
            return                # silent-ok: cosmetic


def _mem_free():
    # Free MicroPython heap in bytes, or -1 when it cannot be asked.  Logged on
    # every boot and every read failure: without it a MemoryError is invisible.
    try:
        import gc
        gc.collect()
        return gc.mem_free()
    except Exception:
        return -1             # silent-ok: cosmetic diagnostic only


def _led(on):
    # The blue LED is the ONLY status a person standing next to an unwired car
    # can read.  Steady blue now means exactly one thing: the app is running.
    try:
        import pyb
        if on:
            pyb.LED(3).on()
        else:
            pyb.LED(3).off()
    except Exception:
        pass                  # silent-ok: an LED is cosmetic


def _flush_log(force=False):
    # Open, append, close - every time.  The board can be reset at any instant
    # (the reset button, a brown-out), and a file left open across a reset is how
    # a FAT filesystem ends up with a dirty entry, which then panics inside the
    # flash driver on the NEXT boot.  A few extra opens are cheap next to a board
    # that will not boot.
    #
    # 2026-12-06: the write is GATED.  A field run must not touch /flash, so the
    # buffer is written only when forced - a terminal event - or when verbose.on
    # says a host is on the other end anyway.  A power cut can then never land in
    # the middle of a log write.
    if not _buf:
        return
    if not (force or _verbose[0]):
        return
    if not _rotated[0]:
        _rotated[0] = True        # rotate on the first write, never at boot
        _rotate_log()
    txt = chr(10).join(_buf) + chr(10)
    del _buf[:]
    try:
        f = open(LOG_PATH, 'a')
        f.write(txt)
        f.close()
    except Exception:
        pass                  # silent-ok: a lost log line must not stop the car


def _traceback_into_log(exc):
    # A Python-level crash should leave a traceback in the log, not just a type
    # name: the field run happens with no cable attached.
    try:
        f = open(LOG_PATH, 'a')
        try:
            # file= as a KEYWORD: on MicroPython it is the 2nd parameter, but on
            # CPython 3.10+ the 2nd positional is 'value', so passing the file
            # positionally silently sends the traceback to stderr instead.  The
            # positional form is kept as a fallback for older firmware.
            try:
                sys.print_exception(exc, file=f)   # MicroPython's own printer
            except Exception:
                # CPython has NO sys.print_exception (verified on 3.12), so an
                # off-board run of this file needs the traceback module.  On the
                # board the line above always wins.
                import traceback
                traceback.print_exception(type(exc), exc, exc.__traceback__, file=f)
        finally:
            f.close()
    except Exception:
        pass                  # silent-ok: the log is best effort


def _dump_previous_log(keep=40):
    # The previous run's black box, handed to the PC that has just come back.
    # Reading /flash is free: the evidence reaches the terminal the moment the
    # USB goes back in, with no REPL extraction and no dependence on the I: cache.
    try:
        f = open(LOG_PATH)
        try:
            txt = f.read()
        finally:
            f.close()
    except Exception:
        return                # silent-ok: there may be no previous log
    lines = txt.split(chr(10))
    if lines and lines[-1] == '':
        del lines[-1]
    for ln in lines[-keep:]:
        try:
            _real_print('PREVLOG | %s' % ln)
        except Exception:
            return            # silent-ok: USB echo is best effort


def _log_line(txt):
    _buf.append(txt)
    if len(_buf) > LOG_MAX_LINES:
        del _buf[0:len(_buf) - LOG_MAX_LINES]   # ring: keep the newest lines
    if _verbose[0]:
        try:
            _real_print(txt)
        except Exception:
            pass                  # silent-ok: USB echo is best effort


def _field_of(txt, key):
    # MicroPython on this board has no 're', and this must never throw: a
    # malformed line simply yields None.
    i = txt.find(key)
    if i < 0:
        return None
    i += len(key)
    j = txt.find(' ', i)
    if j < 0:
        j = len(txt)
    return txt[i:j]


def _mover_latched(cur_cmd):
    # 2026-12-13 (2): THE /flash write gate, in ONE place.
    #
    # WHY: this board's FAT has been destroyed TWICE by a power cut landing
    # inside a log write (2026-12-06: 245 lost chains, every file gone;
    # 2026-12-13: same again, the car then booted with no app at all).  The
    # header states 'nothing is written while the car is driving', but on
    # 2026-12-13 only the 10 s safety net was gated.  _event_note() still
    # force-flushed on EVERY colour transition, and its FIRST MOTION CMD
    # flush fires on a line whose cmd= the app has ALREADY put on the wire -
    # so that one is structurally a write after the car is rolling.
    #
    # cur_cmd is the command carried by the CURRENT line, or None to fall
    # back to the last latched one.  FAIL CLOSED: an unknown command (None,
    # e.g. an app that never prints a STATE line -> move_test.py) counts as
    # 'a mover may be latched', so the gate refuses the write.
    if cur_cmd is None:
        cur_cmd = _seen[1]
    return cur_cmd is None or cur_cmd in _MOTION


def _event_note(txt):
    # FIELD runs only.  Turn the app's own STATE lines into a small, DURABLE
    # black box: when the ball was locked, when the car was first told to move,
    # when the ball was lost, when the stop went out - each with a timestamp, so
    # P1/P4/P7 can be read back off /flash after a power cut.  Only these
    # transitions write, so a run costs a handful of tiny appends, not a stream.
    if not _field_run[0]:
        return
    if txt.find('STATE') != 0:
        return
    colour = _field_of(txt, 'colour=')
    cmd = _field_of(txt, 'cmd=')
    if colour is None and cmd is None:
        return
    if not _primed[0]:
        # The first line of a run only sets the baseline: it must not be logged
        # as 'the ball was lost' just because the run started with no ball.
        _primed[0] = True
        _seen[0] = colour
        _seen[1] = cmd
        return
    try:
        if colour != _seen[0]:
            _seen[0] = colour
            # the driver prints the TEXT 'None', not Python None
            if colour is None or colour == 'None':
                _buf.append('main.py: BALL LOST t=%d ms' % time.ticks_ms())
            else:
                _buf.append('main.py: LOCK colour=%s t=%d ms'
                            % (colour, time.ticks_ms()))
            # 2026-12-13 (2): the line is ALWAYS buffered; the WRITE waits for a
            # moment with no mover latched.  It is not lost - the whole buffer
            # goes out on the next safe flush, above all the STOP transition.
            if not _mover_latched(cmd):
                _flush_log(force=True)
        if cmd != _seen[1]:
            was = _seen[1]
            _seen[1] = cmd
            if cmd in _MOTION:
                if _seen[2] == 0:
                    _seen[2] = 1
                    _buf.append('main.py: FIRST MOTION CMD %s t=%d ms'
                                % (cmd, time.ticks_ms()))
                    if not _mover_latched(cmd):   # 2026-12-13 (2): never mid-drive
                        _flush_log(force=True)
            elif was in _MOTION:
                # the driver LATCHED a motion command and has now sent something
                # else - in this project that is $TZ!/$WAKE!/$DJR!, i.e. the stop
                if _seen[2] == 1:
                    _seen[2] = 2
                    _buf.append('main.py: STOP cmd=%s t=%d ms'
                                % (cmd, time.ticks_ms()))
                    # This is the ONE flush that carries the whole run's black box:
                    # cmd is no longer a mover, so the gate passes and every line
                    # buffered since boot (LOCK / FIRST MOTION / BALL LOST) lands
                    # with it.  P1/P4/P7 stay recoverable after any COMPLETED run.
                    if not _mover_latched(cmd):
                        _flush_log(force=True)
    except Exception:
        pass                  # silent-ok: evidence must never stop the car


def _hook(*args, **kwargs):
    # Replaces builtins.print before the app is loaded, so say() is captured
    # too (the demo does 'say = print' at import time).
    try:
        txt = ' '.join(str(a) for a in args)
    except Exception:
        txt = '<?>'
    _log_line(txt)
    _event_note(txt)
    if _field_run[0]:
        # FIELD run safety net: even if the app prints something this launcher
        # cannot parse, never leave more than LOG_FLUSH_MS of the run unwritten.
        #
        # 2026-12-13: NEVER while a mover is latched.  The header above states the
        # invariant 'nothing is written while the car is driving', but this safety
        # net still flushed /flash every LOG_FLUSH_MS mid-drive -- and a power cut
        # landing inside one of those writes is exactly how the board lost 245
        # chains and every file on 2026-12-06, and again on 2026-12-13 (power
        # cycled mid-run, board came back with an empty disk and no app at all).
        # $TZ! / $WAKE! and the hunt states are NOT in _MOTION, so a search still
        # checkpoints every LOG_FLUSH_MS; a latched $QJ!/$ZZ!/... does not.
        try:
            # 2026-12-13 (2): fail CLOSED through the same helper.  The old test
            # was `_seen[1] not in _MOTION`, which is TRUE when _seen[1] is None -
            # i.e. an app that never prints a STATE line (move_test.py) left this
            # gate wide open for the whole run.
            if not _mover_latched(None):
                if time.ticks_diff(time.ticks_ms(), _last_flush[0]) >= LOG_FLUSH_MS:
                    _last_flush[0] = time.ticks_ms()
                    _flush_log(force=True)
        except Exception:
            pass              # silent-ok: evidence must never stop the car
    _watch[0] += 1
    if _watch[0] >= USB_WATCH_LINES:
        _watch[0] = 0
        if _usb_now():
            # The cable went in while the car was driving.  Stop it and unwind:
            # KeyboardInterrupt is a BaseException, so the app's own
            # 'except Exception' blocks cannot swallow this.
            _stop_the_car()               # stop FIRST: a flash write can stall
            _buf.append('main.py: USB host appeared -> stopping the car')
            _flush_log(force=True)        # terminal write: the host is here
            raise KeyboardInterrupt('USB host appeared')


def _stop_the_car():
    # Belt and braces.  The mainboard LATCHES the last motion command forever, so
    # if this process is interrupted (Ctrl-C, a crash, a reset, or USB plug-in)
    # while the car was driving, the car would keep going with nobody watching it.
    # 2026-12-19: send the 62-byte direct neutral servo frame, NOT $TZ!/$WAKE!.
    # Measured on the replacement STM32 mainboard (2026-12-19, COM9 + UART3):
    # ALL $ commands including $WAKE! emit 0 B (no-op on the new factory board),
    # while {#007P1500T0000!#009P1500T0000!#006P1500T0000!#008P1500T0000!}
    # emits 62 B on both old and new boards and stops all 4 wheels cleanly.
    # The app's own UART object is gone by now, so UART3 is opened here; if even
    # that fails there is nothing further to do.
    try:
        import pyb
        u = pyb.UART(3, 115200)
        for _ in range(3):
            u.write('{#007P1500T0000!#009P1500T0000!#006P1500T0000!#008P1500T0000!}')
            time.sleep_ms(60)
    except Exception:
        pass                     # silent-ok: a stop that cannot be sent is not fatal


def _rotate_log():
    # Keep the log small: /flash is not big, and the previous run's tail is
    # evidence, so it is renamed rather than truncated.
    try:
        if os.stat(LOG_PATH)[6] > LOG_MAX_BYTES:
            try:
                os.remove(PREV_PATH)
            except Exception:
                pass             # silent-ok: nothing to remove
            try:
                os.rename(LOG_PATH, PREV_PATH)
            except Exception:
                pass             # silent-ok: keep appending instead
    except Exception:
        pass                     # silent-ok: no file yet, nothing to rotate


def run():
    _verbose[0] = _flag_present(VERBOSE_FLAG)
    _blink(6, 40)             # 2026-12-07: was (6, 120) - same 6-pulse 'boot' signature, quicker

    if _usb_connected() or _usb_now():
        # A host is attached: this is a debug session.  Refuse loudly enough to
        # be seen on the cable, and leave the car where it is.
        _blink(3, 260)
        _real_print('main.py: USB host present -> debug session, app NOT started')
        _dump_previous_log()
        return

    # Filesystem pre-flight FIRST: 'field.on absent' and 'the filesystem is
    # gone' are indistinguishable to the flag test, and they need different
    # actions (blue 'refused' vs red 'broken').  2026-12-06: a destroyed /flash
    # made this board boot with no app and look simply dead.
    try:
        os.stat(BOARD_DIR)
    except Exception as exc:
        _real_print('main.py: FILESYSTEM UNREADABLE: %s' % exc)
        _led(False)
        _blink_fatal(1)
        return

    if not _flag_present(FIELD_FLAG):
        # Belt and braces on top of the host check, and the one that does not
        # depend on the host's DTR: without the flag this board refuses to drive
        # at all.  Two slow blue pulses distinguish it from the three above.
        _blink(2, 400)
        _real_print('main.py: field.on absent -> debug session, app NOT started')
        return

    try:
        _st = os.statvfs(BOARD_DIR)
        _free = _st[1] * _st[3]
    except Exception:
        _free = -1
    app = APP
    if _flag_present(MOVETEST_FLAG):
        app = MOVETEST_APP
    _log_line('=== main.py boot: t=%d ms verbose=%s free=%d B ram=%d app=%s ==='
              % (time.ticks_ms(), _verbose[0], _free, _mem_free(), app))
    # ONE tiny write BEFORE the car can possibly move, saying 'the app started':
    # that single line is the difference between 'it never ran' and 'it ran and
    # something else was wrong'.  After that the hook keeps the tail fresh.
    _field_run[0] = True
    _last_flush[0] = time.ticks_ms()
    # 2026-12-13 (2): rotate HERE, explicitly, BEFORE the app is loaded.
    # os.remove + os.rename are directory-METADATA writes - the most dangerous
    # kind for FAT, and the ones that produce 'lost chains'.  They used to ride
    # on 'the first flush of this boot', which happens to be this call; pinning
    # them here removes any chance of them being deferred into a mid-drive flush.
    if not _rotated[0]:
        _rotated[0] = True
        _rotate_log()
    _flush_log(force=True)
    if BOARD_DIR not in sys.path:
        sys.path.append(BOARD_DIR)
    # 2026-12-06: this read failed once on a field power-up with an EMPTY error
    # message and the car simply never ran.  Collect first, retry after a pause,
    # and record the exception CLASS plus the free RAM so it names itself next
    # time.  A transient failure must not cost a whole acceptance round.
    src = None
    app_exc = None
    for _try in range(3):
        try:
            src = open(app).read()
            break
        except Exception as exc:
            app_exc = exc
            try:
                import gc
                gc.collect()
            except Exception:
                pass              # silent-ok: retry is best effort
            try:
                time.sleep_ms(300)
            except Exception:
                pass              # silent-ok: retry is best effort
    if src is None:
        _led(False)           # red only, so the code cannot be misread
        _log_line('main.py: APP UNREADABLE %s: %s (%s) ram=%d'
                  % (app, app_exc, type(app_exc).__name__, _mem_free()))
        _real_print('main.py: APP UNREADABLE %s: %s (%s) ram=%d'
                    % (app, app_exc, type(app_exc).__name__, _mem_free()))
        _log_line('main.py: (app slot was %s)' % app)
        _flush_log(force=True)
        _blink_fatal(3 if type(app_exc).__name__ == 'MemoryError' else 2)
        return
    _led(True)                # steady blue == the app is running
    builtins.print = _hook
    exec(src, {'__name__': '__main__'})


try:
    run()
except KeyboardInterrupt:
    builtins.print = _real_print     # give the REPL its voice back
    # 2026-12-13 (2): stop FIRST, exactly like the crash path below.  A flash
    # write can stall and the mainboard latches motion forever, so writing the
    # log before the stop sent the car on with nobody watching it.
    _stop_the_car()
    _log_line('main.py: stopped by user; print restored')
    _flush_log(force=True)           # terminal write
    _real_print('main.py: stopped by user; print restored')
except Exception as exc:
    builtins.print = _real_print     # so the crash is actually readable
    _stop_the_car()                  # stop FIRST: logging must never delay it
    _log_line('main.py: CRASH %s: %s' % (type(exc).__name__, exc))
    _traceback_into_log(exc)
    _flush_log(force=True)           # terminal write: the app has already died
    _real_print('main.py: CRASH %s: %s' % (type(exc).__name__, exc))
    _led(False)
    _blink_fatal(4)                  # advertise the fault once the car is safe
    raise
finally:
    _led(False)
    builtins.print = _real_print     # belt and braces: never leave it silent
    _flush_log(force=True)           # terminal write: last chance for evidence
    _stop_the_car()                  # never leave the car driving unattended
