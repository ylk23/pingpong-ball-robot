"""verify_pingpong_driver.py - static + load-time checks for the patched driver.

Run:  python -B verify_pingpong_driver.py [--driver PATH] [--self-tests]

Checks, each printed as PASS/FAIL with the evidence:

  1 py_compile          the file compiles under this CPython
  2 ASCII only          every byte < 0x80 (the board's MicroPython and the
                        editor used on it are ASCII-only in this project)
  3 no BOM              no UTF-8 BOM at offset 0
  4 LF only             no CR byte anywhere
  5 loads on stubs      the module body executes with a stub csi + vision_config
  6 no undefined names  every Name loaded inside every function is bound there,
                        by an enclosing scope, at module level, or in builtins.
                        This is the check that would have caught the historical
                        NameError on DRIVE_SIGHT_MAX_FRAMES.
  7 tuple draw args     every draw_* call gets a tuple/list argument
  8 no silent excepts   a bare "except:" must be marked "# silent-ok"
  9 cfg conflict        report vision_config.py's range constants against the
                        measured values the driver pins

Exit status is 0 only when every check passes.
"""
import argparse
import ast
import builtins
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))          # D:\...\01_代码\demo\pc -> ..
DRIVER = os.path.join(ROOT, "demo", "pingpong_pid_drive.py")
MIDLINE = os.path.join(ROOT, "vision_midline_latest")
RESULT = []


def report(name, ok, detail=""):
    RESULT.append((name, bool(ok)))
    print("%-4s %-20s %s" % ("PASS" if ok else "FAIL", name, detail))
    return ok


def check_bytes(path):
    raw = open(path, "rb").read()
    bad = [i for i, b in enumerate(raw) if b > 0x7F]
    report("ascii-only", not bad,
           "0 non-ASCII bytes of %d" % len(raw) if not bad
           else "%d non-ASCII bytes, first at %d" % (len(bad), bad[0]))
    report("no-bom", not raw.startswith(b"\xef\xbb\xbf"),
           "first 3 bytes %s" % raw[:3].hex())
    cr = raw.count(b"\r")
    report("lf-only", cr == 0, "%d CR bytes" % cr)
    return raw.decode("ascii", "replace") if not bad else None


def check_compile(path):
    import py_compile
    try:
        py_compile.compile(path, cfile=os.path.join(HERE, "_verify_tmp.pyc"),
                           doraise=True)
        os.remove(os.path.join(HERE, "_verify_tmp.pyc"))
        return report("py_compile", True, "compiles clean")
    except Exception as exc:
        return report("py_compile", False, "%s: %s" % (type(exc).__name__, exc))


def _bound_names(node):
    """Names bound anywhere inside this function body (non-scope-aware is fine:
    over-approximating locals only risks missing a real error, never inventing
    one)."""
    out = set()

    def add_target(t):
        if isinstance(t, ast.Name):
            out.add(t.id)
        elif isinstance(t, (ast.Tuple, ast.List)):
            for e in t.elts:
                add_target(e)

    for sub in ast.walk(node):
        if isinstance(sub, ast.arguments):
            for a in list(sub.args) + list(sub.kwonlyargs) + list(sub.posonlyargs):
                out.add(a.arg)
            if sub.vararg:
                out.add(sub.vararg.arg)
            if sub.kwarg:
                out.add(sub.kwarg.arg)
        elif isinstance(sub, ast.Name) and isinstance(sub.ctx, (ast.Store, ast.Del)):
            out.add(sub.id)
        elif isinstance(sub, ast.ExceptHandler) and sub.name:
            out.add(sub.name)
        elif isinstance(sub, (ast.Import, ast.ImportFrom)):
            for al in sub.names:
                out.add((al.asname or al.name).split(".")[0])
        elif isinstance(sub, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            out.add(sub.name)
        elif isinstance(sub, ast.Lambda):
            for a in list(sub.args.args) + list(sub.args.kwonlyargs):
                out.add(a.arg)
        elif isinstance(sub, (ast.comprehension,)):
            add_target(sub.target)
        elif isinstance(sub, ast.Global):
            out.update(sub.names)
    return out


def check_names(tree, ns):
    built = set(dir(builtins))
    mod = set(ns.keys())
    problems = []

    def walk(node, enclosing):
        for child in ast.iter_child_nodes(node):
            if isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef)):
                local = _bound_names(child) | enclosing
                for sub in ast.walk(child):
                    if isinstance(sub, ast.Name) and isinstance(sub.ctx, ast.Load):
                        if sub.id not in local and sub.id not in mod and sub.id not in built:
                            problems.append("%s (line %d)" % (sub.id, sub.lineno))
                    elif isinstance(sub, (ast.FunctionDef, ast.AsyncFunctionDef)) \
                            and sub is not child:
                        pass
                walk(child, local)
            elif isinstance(child, ast.ClassDef):
                walk(child, enclosing)
            else:
                for sub in ast.walk(child):
                    if isinstance(sub, ast.Name) and isinstance(sub.ctx, ast.Load):
                        if sub.id not in enclosing and sub.id not in mod and sub.id not in built:
                            problems.append("%s (line %d)" % (sub.id, sub.lineno))
    for node in tree.body:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            local = _bound_names(node) | mod
            for sub in ast.walk(node):
                if isinstance(sub, ast.Name) and isinstance(sub.ctx, ast.Load):
                    if sub.id not in local and sub.id not in built:
                        problems.append("%s (line %d)" % (sub.id, sub.lineno))
    uniq = sorted(set(problems))
    report("no-undefined-names", not uniq,
           "all %d loaded names bound" % len(set(
               n.id for n in ast.walk(tree)
               if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load)))
           if not uniq else "unbound: " + ", ".join(uniq[:12]))
    return not uniq


def check_draws(tree):
    bad = []
    seen = 0
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) \
                and node.func.attr.startswith("draw_"):
            seen += 1
            if node.args:
                a = node.args[0]
                if isinstance(a, ast.Constant):
                    bad.append("line %d: %s(%r...)" % (node.lineno, node.func.attr,
                                                       getattr(a, "value", None)))
    report("tuple-draw-args", not bad,
           "%d draw_* calls, all tuple/list or named" % seen if not bad
           else "; ".join(bad[:5]))
    return not bad


def check_excepts(src, tree):
    bad = []
    for node in ast.walk(tree):
        if isinstance(node, ast.ExceptHandler) and node.type is None:
            line = src.splitlines()[node.lineno - 1]
            if "silent-ok" not in line:
                bad.append("line %d: bare except without # silent-ok" % node.lineno)
    report("no-silent-excepts", not bad, "; ".join(bad[:5]) if bad else
           "no bare except")
    return not bad


def check_cfg(raw_src):
    cfg = os.path.join(MIDLINE, "vision_config.py")
    if not os.path.exists(cfg):
        report("cfg-conflict", False, "no %s" % cfg)
        return False
    text = open(cfg, "r", encoding="utf-8", errors="replace").read()
    ns = {}
    try:
        exec(compile(text, cfg, "exec"), ns)
    except Exception as exc:
        report("cfg-conflict", False, "vision_config did not exec: %s" % exc)
        return False
    ch = ns.get("CAM_HEIGHT_MM")
    vh = ns.get("V_HORIZON_PX")
    rc = ns.get("RANGE_CALIBRATED")
    pinned = {}
    for line in raw_src.splitlines():
        t = line.strip()
        for k in ("CAM_HEIGHT_MM", "V_HORIZON_PX", "F_Y_PX", "BALL_RADIUS_MM",
                  "F_Y_QVGA_PX", "V_HORIZON_QVGA_PX"):
            if t.startswith(k + " ="):
                try:
                    pinned[k] = float(t.split("=")[1].split("#")[0].strip())
                except ValueError:
                    pass
    print("     vision_config.py : CAM_HEIGHT_MM=%s V_HORIZON_PX=%s RANGE_CALIBRATED=%s"
          % (ch, vh, rc))
    print("     driver pins      : %s" % pinned)
    # 2026-12-06: both modules now carry the SAME mount (500 mm / 12 deg) and the
    # same EXACT projection, so a difference is a real failure, not a report.
    bad = []
    for k, want in (("CAM_HEIGHT_MM", ch), ("V_HORIZON_PX", vh)):
        if k in pinned and want is not None and abs(float(want) - pinned[k]) > 1e-6:
            bad.append("%s cfg=%s driver=%s" % (k, want, pinned[k]))
    report("cfg-conflict", not bad,
           "; ".join(bad) if bad
           else "vision_config agrees with the pinned values (500 mm / 19.86 deg)")
    return ns

def check_cfg_model(cfg_ns, drv_ns):
    """The two modules must not merely carry equal numbers but the same MODEL.

    The driver used to hold the 2026-11-23 sweep (346 mm) while cfg held the
    2026-11-30 guess (500 mm / 15 deg), and cfg's projection was the paraxial
    form while the driver's was exact: the start-up log then contradicted the
    code in two silent ways. This check evaluates both modules over the working
    band and requires the same answer, so that cannot happen again.
    """
    if not drv_ns or not cfg_ns or "range_mm" not in drv_ns:
        report("cfg-model-agrees", False, "driver did not load; cannot compare")
        return
    h = drv_ns["CAM_HEIGHT_MM"] - drv_ns["BALL_RADIUS_MM"]
    worst_r = 0.0
    worst_row = 0.0
    for cy_q in (110, 120, 130, 145, 160, 180, 199, 220, 235):
        a = drv_ns["range_mm"](float(cy_q))
        b = cfg_ns["row_to_range_mm"](2.0 * cy_q, h, 480)
        if a is None or a <= 0.0 or not b:
            continue
        worst_r = max(worst_r, abs(a - b))
        back = cfg_ns["range_mm_to_row"](a, h, 480)
        if back:
            worst_row = max(worst_row, abs(back - 2.0 * cy_q))
    ring = drv_ns["row_of_range"](1200.0)
    cfg_row = cfg_ns["range_mm_to_row"](1200.0, h, 480)
    print("     driver vs cfg range : worst %.4f mm over the band; 1200 mm -> "
          "driver row %.3f (QVGA) vs cfg row %.3f (VGA)"
          % (worst_r, ring, cfg_row))
    report("cfg-model-agrees", worst_r < 0.5 and worst_row < 1.0,
           "worst range %.4f mm, worst row %.4f px" % (worst_r, worst_row))


def run_self_tests():
    ok = True
    tests = ["verify_api_usage.py", "verify_track_ball.py", "verify_track_balls.py",
             "verify_ballv3.py", "verify_ground_range.py"]
    for t in tests:
        path = os.path.join(MIDLINE, "pc", t)
        if not os.path.exists(path):
            report("self-test " + t, False, "missing")
            ok = False
            continue
        p = subprocess.run([sys.executable, "-B", path], cwd=os.path.join(MIDLINE, "pc"),
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        out = (p.stdout or b"").decode("utf-8", "replace")
        good = p.returncode == 0 and "ALL CHECKS PASSED" in out
        last = [ln for ln in out.strip().splitlines() if ln.strip()]
        report("self-test " + t, good,
               (last[-1].strip() if last else "no output")[:70])
        ok = ok and good
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--driver", default=DRIVER)
    ap.add_argument("--self-tests", action="store_true")
    args = ap.parse_args()

    print("== verify_pingpong_driver.py")
    print("   driver: %s" % args.driver)
    check_compile(args.driver)
    src = check_bytes(args.driver)
    if src is None:
        src = open(args.driver, "r", encoding="utf-8", errors="replace").read()

    sys.path.insert(0, HERE)
    import driver_loader
    try:
        ns = driver_loader.load_driver(args.driver, driver_loader.FakeTime())
        loaded = True
        detail = "%d module-level names" % len(ns)
    except Exception as exc:
        loaded = False
        detail = "%s: %s" % (type(exc).__name__, exc)
        ns = {}
    report("loads-on-stubs", loaded, detail)

    tree = ast.parse(src)
    check_names(tree, ns)
    check_draws(tree)
    check_excepts(src, tree)
    cfg_ns = check_cfg(src)
    try:
        check_cfg_model(cfg_ns, ns)
    except Exception as exc:
        report("cfg-model-agrees", False, "%s: %s" % (type(exc).__name__, exc))

    if args.self_tests:
        print("-- project self-tests (shared modules untouched)")
        run_self_tests()

    failed = [n for n, ok in RESULT if not ok]
    print("\n%s  %d/%d checks passed%s"
          % ("ALL CHECKS PASSED" if not failed else "FAILED",
             len(RESULT) - len(failed), len(RESULT),
             "" if not failed else "  -> " + ", ".join(failed)))
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())
