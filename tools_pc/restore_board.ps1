# restore_board.ps1 -- put every file the OpenMV board needs back, and PROVE it
# from the board's own report.
#
# REWRITTEN 2026-12-13 (2).  The old version was NOT trustworthy:
#   * it copied to I: and then compared Get-FileHash(I:...) against the PC
#     source.  Both sides of that comparison are the PC's view of the volume, so
#     it proved nothing about what the BOARD can see - and I: is documented as
#     one-way and stale for board-created files.
#   * 2026-12-06 MEASURED that on a freshly formatted FAT16 / 512 B-cluster
#     volume a Windows -> board copy did NOT take effect on the board.  A wiped
#     disk is exactly the state this script exists for.
#
# It now delegates to deploy.py --via repl, which writes from the BOARD side,
# checksums on the board, compares against the PC, and re-checks in a FRESH REPL
# session.  One invocation does everything: EVERY deploy.py run rewrites all four
# files, so a separate --arm / --movetest-off step would rewrite the disk twice
# for nothing.  The I: drive is not used at all.
#
# NOTE FOR MAINTAINERS: this file contains non-ASCII path literals (01_代码) and
# MUST be saved as UTF-8 **with a BOM**.  MEASURED 2026-12-13: Windows PowerShell
# 5.1 reads a UTF-8-without-BOM .ps1 as GBK, so that path decoded to mojibake and
# the script died with 'deploy.py not found'.  Keep the BOM.
#
# Run:   powershell -ExecutionPolicy Bypass -File ./restore_board.ps1
# This ARMS THE CAR (creates /flash/field.on).  Disarm afterwards with:
#        python deploy.py --disarm

$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $PSScriptRoot))
$link = Join-Path $root '01_代码/联调_20261206'

$py = (Get-Command python -ErrorAction SilentlyContinue).Source
if (-not $py) {
    $py = 'C:/Users/yangl/.dsh/dsh-runtimes/dsh-primary-runtime/dependencies/python/python.exe'
}
if (-not (Test-Path $py)) { throw 'no python interpreter found (PATH and the packaged runtime both failed)' }
if (-not (Test-Path (Join-Path $link 'deploy.py'))) { throw ('deploy.py not found under ' + $link) }

$srcs = @(
    '01_代码/demo/main.py',
    '01_代码/demo/pingpong_pid_drive.py',
    '01_代码/vision_midline_latest/vision_config.py',
    '01_代码/demo/move_test.py'
)
foreach ($s in $srcs) {
    $p = Join-Path $root $s
    if (-not (Test-Path $p)) { throw ('source missing: ' + $p) }
}

Push-Location $link
try {
    '=== 1/2  restore: write from the board side, verify, re-check in a fresh REPL session ==='
    '     This step is AUTHORITATIVE and fatal on failure: it is the only check that'
    '     compares the board checksum against the PC and repeats it in a new session.'
    & $py -B deploy.py --via repl --verify --arm --movetest-off --verbose-off
    $rc = $LASTEXITCODE
    'deploy.py exit code: ' + $rc
    if ($rc -ne 0) { throw ('deploy.py failed, exit code ' + $rc) }

    '=== 2/2  read back what the BOARD says it has (read-only, ADVISORY) ==='
    '     Opening COM7 resets the board and /flash/main.py then sits in its USB grace'
    '     window, so this read-only pass can hit a transient REPL race.  It is retried'
    '     once; a second failure is a WARNING, never a failed restore - step 1/2 is'
    '     what proves the disk.'
    $statusOk = $false
    for ($i = 1; $i -le 2; $i++) {
        & $py -B deploy.py --status
        if ($LASTEXITCODE -eq 0) { $statusOk = $true; break }
        if ($i -lt 2) {
            '.. the read-only read-back hit a transient REPL race; retrying'
            Start-Sleep -Seconds 2
        }
    }
    if ($statusOk) {
        'read-back exit code: 0'
    } else {
        '!!! WARNING: the read-only read-back failed twice.  The RESTORE itself is'
        '!!! verified (step 1/2 PASSED) - but re-run  python deploy.py --status  when'
        '!!! the board is idle, to look at the disk again.'
    }
} finally {
    Pop-Location
}

'--- TRUST ONLY the "as reported BY THE BOARD" block above. ---'
'Expected there: field.on 0 B; main.py / pingpong_pid_drive.py / vision_config.py / move_test.py present;'
'                verbose.on and movetest.on absent (a "?" beside a name means stat failed == absent).'
'The car is now ARMED (field.on exists). Disarm with:  python deploy.py --disarm'
'RESTORE SCRIPT DONE'
exit 0
