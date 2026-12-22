import hashlib, shutil, os, time
src = r"D:\捡球机器人\01_代码\demo\pingpong_pid_drive.py"
dst = r"I:\pingpong_pid_drive.py"

a = open(src, "rb").read()
print("source      : %d B  sha256 %s" % (len(a), hashlib.sha256(a).hexdigest()[:16]))
print("on I: BEFORE: %d B" % os.path.getsize(dst))
try:
    import ctypes
    free = ctypes.c_ulonglong(0)
    ctypes.windll.kernel32.GetDiskFreeSpaceExW(ctypes.c_wchar_p("I:\\"), None, None, ctypes.byref(free))
    print("free on I:  : %.2f MB" % (free.value / 1048576.0))
except Exception as e:
    print("free on I:  : unknown (%s)" % e)
print()

ok = False
for attempt in range(1, 6):
    try:
        shutil.copyfile(src, dst)
        time.sleep(1.0)
        b = open(dst, "rb").read()
    except Exception as e:
        print("  attempt %d: write/read failed: %s" % (attempt, e))
        time.sleep(1.5)
        continue
    same = (a == b)
    print("  attempt %d: wrote and read back %d B, sha256 %s, identical=%s"
          % (attempt, len(b), hashlib.sha256(b).hexdigest()[:16], same))
    if same:
        ok = True
        break
    time.sleep(1.5)
print()
print("DEPLOY %s" % ("OK" if ok else "FAILED"))
print("on I: AFTER : %d B  (old version was 92035 B)" % os.path.getsize(dst))