#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""preflight_offline.py -- 出发前「完全不碰硬件」的预检，一条命令给出 go / no-go。

2026-12-07 新建（共享任务 task-7）。为什么要有它：
    12-07 22:1x 把 KEEPALIVE_MS=1000 的修复上了板，但「感知 + 运动合起来的脱机跑」
    仍然没做成。每次出发前都要人肉重跑 7 个离线自检、逐字节核对板载三件套、
    心算常量；漏一项就白跑一轮（历史上已经白跑过 4 轮脱机）。本脚本把这些
    「出发前硬项」串成一条命令；任一硬项失败即退出码非 0（NO-GO）。

本脚本自身的纪律（硬性）：
    * 不打开、不探测、不复位任何串口；不 import serial / pyb / machine。
    * 只做三件事：读本地文件、静态扫描、跑纯离线自检子进程。
    * 子进程脚本启动前先静态扫描：只要提到 COM7 / COM9 / serial / 开串口工具
      （openmv_repl / link_check / motor_test / board_banner / ports / deploy /
      read_runlog），就拒绝运行并记 FAIL —— 这就是「不触碰 COM」的显式断言。

用法（Python 统一用打包解释器，务必加 -B，避免生成 __pycache__）：
    <打包 python.exe> -B preflight_offline.py
退出码：0 = GO（全部硬项通过）；1 = NO-GO（有硬项失败）。
"""

import hashlib
import os
import re
import subprocess
import sys
import time

try:
    sys.stdout.reconfigure(errors="replace")   # 控制台是 GBK 时也不要因某个字符崩溃
    if not sys.stdout.isatty():
        # 2026-12-07: 输出被管道/文件接走时用 UTF-8（交互式控制台保持系统编码不变），
        # 否则重定向到别的工具时中文会变乱码。
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, os.pardir, os.pardir))
LINK_DIR = os.path.join(ROOT, "01_代码", "联调_20261206")

# ---------------------------------------------------------------------------
# 期望表：下一轮只改这里。None = 期望该常量在本版源码里「不存在」。
#   ALIVE_MS / TURN_ESCAPE_MS：2026-12-07 驱动侧已新增这两个常量，默认都是 0（关闭）。
#   0 = 关闭；只有把新固件（含 $ALIVE! 死人开关）刷上板之后，ALIVE_MS 才允许改成正数。
#   WAKE_ON_START=True 是布尔量（不是数字），本表只比对数字常量，故不列入。
# ---------------------------------------------------------------------------
EXPECTED = {
    "KEEPALIVE_MS": 1000,
    "TURN_DEADZONE_PX": 64,
    "TURN_PULSE_MS": 100,
    "TURN_SETTLE_MS": 0,
    "SEARCH_PULSE_MS": 500,
    "SEARCH_SETTLE_MS": 0,
    "PICKUP_PAUSE_MS": 300,
    "STOP_AFTER_LOST_MS": 2000,
    # 2026-12-14: pulse-limited turning + the pickup window.
    "ALIVE_MS": 0,
    "TURN_ESCAPE_MS": 0,
}
CONST_SRC = "01_代码/demo/pingpong_pid_drive.py"

BOARD_FILES = [
    ("01_代码/demo/main.py", True,
     "脱机自启动入口（默认静音 + 恢复 print）"),
    ("01_代码/demo/pingpong_pid_drive.py", True,
     "视觉驱动（板上跑的 app）"),
    ("01_代码/vision_midline_latest/vision_config.py", True,
     "参数唯一入口（驱动 import 它）"),
    ("01_代码/demo/move_test.py", False,
     "裸前进测试（若有）"),
]

SUITE = [
    ("01_代码/vision_midline_latest/pc/verify_api_usage.py", "静态守卫：OpenMV V5 API 用法"),
    ("01_代码/vision_midline_latest/pc/verify_track_ball.py", "单球跟踪"),
    ("01_代码/vision_midline_latest/pc/verify_track_balls.py", "多球 / 闸门"),
    ("01_代码/vision_midline_latest/pc/verify_ballv3.py", "V3 检测器"),
    ("01_代码/vision_midline_latest/pc/verify_ground_range.py", "地面测距模型"),
    ("01_代码/联调_20261206/pc_launcher_test.py", "启动器 10 场景（含野外 4 条写入闸门）"),
    ("01_代码/联调_20261206/pc_movetest_check.py", "开机自检动作（原地自转一周）逻辑"),
    ("01_代码/demo/pc/verify_detect_v2.py", "检测 V2（多带单扫 / 局部相对票 / 旋转框）"),
    ("01_代码/demo/pc/fuzz_detect_v2.py", "检测 V2 独立模糊测试（6000 次随机规格）"),
    # 2026-12-14: the duty-cycled turn controller.  Loads the driver with the same
    # stub harness and checks pulse/settle timing, the reset semantics, and that
    # no non-comment $TZ! survives anywhere (it does not stop this car).
    ("01_代码/demo/pc/verify_pulse_turn.py", "脉冲限速自转 / 停车指令（占空比 + 无 $TZ! 残留）"),
    ("01_代码/联调_20261206/pc_spin_selftest.py", "原地自转标定工具的离线自检（不碰串口）"),
]

COM_TOUCH = (
    "import serial", "from serial", "serial.Serial", "pyserial",
    "COM7", "COM9", "openmv_repl", "link_check.py", "motor_test.py",
    "board_banner.py", "ports.py", "deploy.py", "read_runlog.py",
)
FORBIDDEN_MODULES = ("serial", "usb", "pyb", "machine")

HARD_FAIL = []


def title(text):
    print("")
    print("=" * 78)
    print(text)
    print("=" * 78)


def sha16(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()[:16]


def decode(raw):
    for enc in ("ascii", "utf-8", "gbk"):
        try:
            return raw.decode(enc)
        except UnicodeDecodeError:
            continue
    return raw.decode("utf-8", "replace")


def check_board_files():
    title("① 板载三件套 + 启动器：字节数 / sha256 前16 / 纯 ASCII / 无 BOM / CR=0")
    for rel, required, note in BOARD_FILES:
        path = os.path.join(ROOT, rel)
        label = rel.replace("/", os.sep)
        if not os.path.isfile(path):
            if required:
                print("  FAIL  %-56s 不存在（%s）" % (label, note))
                HARD_FAIL.append("缺少板载文件 %s" % rel)
            else:
                print("  SKIP  %-56s 不存在（可选文件，未部署）" % label)
            continue
        with open(path, "rb") as fh:
            raw = fh.read()
        ascii_ok = all(b < 128 for b in raw)
        bom = raw[:3] == bytes([0xEF, 0xBB, 0xBF])
        cr = raw.count(13)
        bad = []
        if not ascii_ok:
            bad.append("非 ASCII")
        if bom:
            bad.append("有 BOM")
        if cr:
            bad.append("CR=%d" % cr)
        status = "PASS" if not bad else "FAIL"
        print("  %-4s  %-56s %7d B  sha256:%s  ascii=%s bom=%s cr=%d  %s"
              % (status, label, len(raw), sha16(path), ascii_ok, bom, cr,
                 "; ".join(bad) if bad else "OK"))
        if bad:
            HARD_FAIL.append("%s: %s" % (rel, "; ".join(bad)))


def com_guard_scan():
    title("② COM 守卫：静态扫描即将运行的子进程脚本（本脚本不触碰任何串口）")
    for rel, note in SUITE:
        path = os.path.join(ROOT, rel)
        if not os.path.isfile(path):
            print("  SKIP  %-56s 不存在（③ 会记 FAIL）" % rel)
            continue
        text = decode(open(path, "rb").read())
        hits = [p for p in COM_TOUCH if p in text]
        if hits:
            print("  FAIL  %-56s 命中 %s" % (rel, hits))
            HARD_FAIL.append("%s 提到开串口的工具 %s：按纪律拒绝运行" % (rel, hits))
        else:
            print("  PASS  %-56s 无 serial / COM / 开串口工具引用" % rel)
    loaded = [m for m in FORBIDDEN_MODULES if m in sys.modules]
    if loaded:
        print("  FAIL  本进程已加载串口相关模块：%s" % loaded)
        HARD_FAIL.append("本进程加载了串口模块 %s" % loaded)
    else:
        print("  PASS  本进程未加载任何串口模块（%s）" % ", ".join(FORBIDDEN_MODULES))
    print("  说明：全程只读文件 + 跑纯离线自检子进程；不发一个字节、不复位任何板子。")


def parse_items(text):
    n_pass = 0
    n_fail = 0
    for line in text.splitlines():
        token = line.strip().split(" ", 1)[0].strip()
        if token == "PASS":
            n_pass += 1
        elif token == "FAIL":
            n_fail += 1
        elif token.startswith("[PASS]") or token.startswith("[FAIL]"):
            # fuzz_detect_v2.py tags every line [PASS][SPEC] / [FAIL][EXT]
            if token.startswith("[PASS]"):
                n_pass += 1
            else:
                n_fail += 1
    m = re.search("ALL CHECKS PASSED ([0-9]+)", text)
    if m:
        n_pass = int(m.group(1))
    m = re.search("checks: total=([0-9]+) passed=([0-9]+) failed=([0-9]+)", text)
    if m:
        n_pass = int(m.group(2))
        n_fail = int(m.group(3))
    return n_pass, n_fail


def run_suite():
    title("③ 离线自检套件（子进程运行；逐个 PASS / FAIL + 项数）")
    for rel, note in SUITE:
        path = os.path.join(ROOT, rel)
        if not os.path.isfile(path):
            print("  FAIL  %-56s 不存在（%s）" % (rel, note))
            HARD_FAIL.append("缺少自检脚本 %s" % rel)
            continue
        try:
            proc = subprocess.run([sys.executable, "-B", path], cwd=ROOT,
                                  stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, timeout=600)
            rc = proc.returncode
            out = decode(proc.stdout)
        except subprocess.TimeoutExpired:
            print("  FAIL  %-56s 超时 > 600 s" % rel)
            HARD_FAIL.append("%s 超时 > 600 s" % rel)
            continue
        n_pass, n_fail = parse_items(out)
        ok = (rc == 0 and n_fail == 0)
        print("  %-4s  %-56s 退出码=%d  项数 %d/%d  （%s）"
              % ("PASS" if ok else "FAIL", rel, rc, n_pass, n_pass + n_fail, note))
        if not ok:
            for line in out.splitlines():
                head = line.strip().split(" ", 1)[0].strip()
                if head == "FAIL" or head.startswith("[FAIL]"):
                    print("          " + line.strip()[:130])
            HARD_FAIL.append("%s 失败（退出码 %d，FAIL 项 %d）" % (rel, rc, n_fail))


def read_constants():
    title("④ 关键常量：从驱动源码正则读出，与本轮 EXPECTED 表对比")
    path = os.path.join(ROOT, CONST_SRC)
    if not os.path.isfile(path):
        print("  FAIL  找不到驱动源码 %s" % CONST_SRC)
        HARD_FAIL.append("找不到驱动源码 %s" % CONST_SRC)
        return
    text = decode(open(path, "rb").read())
    print("  源码：%s" % CONST_SRC)
    print("  %-20s %-14s %-14s %s" % ("常量", "当前值", "期望值", "判定"))
    for name in EXPECTED:
        want = EXPECTED[name]
        m = re.search("^ *" + re.escape(name) + " *= *([0-9]+([.][0-9]+)?)",
                      text, re.M)
        got = float(m.group(1)) if m else None
        if got is None:
            got_disp = "无(None)"
        else:
            got_disp = str(int(got)) if got == int(got) else str(got)
        if want is None:
            want_disp = "None(期望缺失)"
            ok = got is None
        else:
            want_disp = str(want)
            ok = got is not None and abs(got - float(want)) < 1e-9
        print("  %-20s %-14s %-14s %s"
              % (name, got_disp, want_disp, "PASS" if ok else "FAIL"))
        if not ok:
            HARD_FAIL.append("常量 %s 当前=%s 期望=%s" % (name, got_disp, want_disp))
    print("  注：ALIVE_MS=0 / TURN_ESCAPE_MS=0 表示两个 2026-12-07 新增开关都关着（")
    print("      单变量纪律：本轮只验 KEEPALIVE 修复）。ALIVE_MS 只有在新固件上板后才可置正数。")


def print_next_steps():
    title("⑤ 接 USB 之后的推荐命令序列（对齐 联调步骤.md / README.md，命令名不改）")
    print("  cd %s" % LINK_DIR)
    rows = [
        ("python ports.py --probe",
         "1 端口：COM7 = 相机 37C5:124A，COM9 = 主板 CH340 1A86:7523"),
        ("python board_banner.py --seconds 8",
         "2 听开机横幅；听不到是正常结果，不能当故障证据"),
        ("python link_check.py --live --from pc",
         "2 存活探测：$WAKE! / $QS! 都是非运动命令"),
        ("python deploy.py --status",
         "3 板子自报 /flash 列表；不要点 I: 盘"),
        ("python read_runlog.py --prev",
         "3 先读日志：上一轮跑到哪一步"),
        ("python link_check.py",
         "4 只打印计划，不发字节"),
        ("python link_check.py --live",
         "4 相机侧发 $WAKE! / $QS!，看回执"),
        ("python deploy.py --dry-run",
         "5 仅当板载 .py 需要更新时才做：先干跑"),
        ("python deploy.py",
         "5 真部署；必须看到每个文件 VERIFY : PASS"),
        ("python motor_test.py --monitor --seconds 30",
         "6 被动看主板被命令了什么（一个字节都不发）"),
    ]
    for cmd, why in rows:
        print("    %-46s %s" % (cmd, why))
    print("  脱机跑（唯一能验运动的方式，必须先过 ⑥ 五条闸门）:")
    print("    python deploy.py --arm        # 建 field.on，一上电就自动跑")
    print("    拔 USB -> 接电池 -> 电源开关 ON -> 按核心板 K2 复位 -> 听 3 声滴")
    print("    车自己跑 -> 停稳 10 s 后再插 USB -> python read_runlog.py --prev --expect-stop-ms 1500 --tol-ms 200")
    print("    收尾：python deploy.py --disarm")


def print_gates():
    title("⑥ 五条现场闸门（缺一不可；任一条不过就不要开跑）")
    print("  闸门1 动力轨：开关 ON -> 断电再上电 -> 听到「3 声滴」；听不到就不要开始。")
    print("        ⚠️ 本车【没有风扇】、叶轮也未接电路：固件上电自检里那段「叶轮全速直通 1.2 s」")
    print("           （z_main.c:196  fan_full_speed_test(1200)）在本车【听不到、也看不到】。别等风扇。")
    print("           那不是故障：那段自检存在的意义就是暴露叶轮没接线，不转是预期结果。")
    print("           上电序列：开机动作(3 声滴) -> STOP 帧 -> 叶轮自检(本车无声) -> 主循环；")
    print("           四轮上电不动也正常（固件上电结尾显式发了 car_run(0,0,0,0)，z_main.c:185）。")
    print("           且「3 声滴」只在【拔掉 USB 的脱机】状态下算数：插着 USB 时主板靠 USB 也能响。")
    print("  闸门2 摆球：球放 1.5-2 m；1 m 时整段动作只有约 1 s，现场看起来就像没动。")
    print("  闸门3 跑动期间绝不插 USB：插线是按设计主动停车；等车停稳 10 s 再插。")
    print("  闸门4 先读日志、再部署：要日志就先读；不要在 IDE / 资源管理器里点 I: 盘。")
    print("  闸门5 车停稳后等 5 s 再断电：停车那一刻 main.py 正好在把这一轮的 run.log")
    print("        写进 /flash（写完整轮黑匣子的唯一时机）。断电撞上写入，就是 2026-12-06 和")
    print("        12-13 两次清空主板：FAT 损坏 -> 下次开机格式化 -> 没有 main.py -> 车装死。")


def verdict():
    print("")
    print("=" * 78)
    if HARD_FAIL:
        print("NO-GO —— 有 %d 项硬失败：" % len(HARD_FAIL))
        for item in HARD_FAIL:
            print("  - " + item)
        print("先修掉上面每一条，再出发。")
        return 1
    print("GO —— 全部硬项通过：板载文件字节 / 编码 / 哈希已记录，%d 项离线自检全绿，"
          % len(SUITE))
    print("      关键常量与本轮 EXPECTED 一致。")
    print("注意：以上全是离线结论。链路通不通、动力轨有没有电、车动不动，")
    print("      只能接 USB 后按 ⑤ 的命令序列和 ⑥ 的五条闸门在现场验证。")
    return 0


def main():
    print("preflight_offline.py —— 出发前离线预检（不碰任何硬件）")
    print("时间：%s" % time.strftime("%Y-%m-%d %H:%M:%S"))
    print("项目根：%s" % ROOT)
    print("解释器：%s" % sys.executable)
    check_board_files()
    com_guard_scan()
    run_suite()
    read_constants()
    print_next_steps()
    print_gates()
    return verdict()


if __name__ == "__main__":
    sys.exit(main())
