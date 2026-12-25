param(
    [string]$ToolchainRoot = ''
)
# 'Continue', not 'Stop': GCC writes diagnostics to stderr, and with 'Stop'
# PowerShell turns any stderr line into a NativeCommandError. Errors are still
# detected through $LASTEXITCODE after every native call.
$ErrorActionPreference = 'Continue'
$root = $PSScriptRoot
if ([string]::IsNullOrEmpty($root)) {
    $root = (Get-Location).Path
}
$out  = Join-Path $root 'build'
New-Item -ItemType Directory -Path $out -Force | Out-Null

# Locate arm-none-eabi-gcc: 1) -ToolchainRoot, 2) PATH, 3) common OpenMV IDE installs
$toolchainRoot = $ToolchainRoot
if ([string]::IsNullOrEmpty($toolchainRoot)) {
    $inPath = Get-Command arm-none-eabi-gcc -ErrorAction SilentlyContinue
    if ($inPath) {
        $toolchainRoot = Split-Path (Split-Path $inPath.Source -Parent) -Parent
    } else {
        foreach ($cand in @(
            'C:\Program Files\OpenMV IDE\share\qtcreator\arm',
            'D:\OpenMV\share\qtcreator\arm',
            'D:\捡球机器人\openmvide\share\qtcreator\arm'
        )) {
            if (Test-Path (Join-Path $cand 'bin\arm-none-eabi-gcc.exe')) {
                $toolchainRoot = $cand; break
            }
        }
    }
}
if ([string]::IsNullOrEmpty($toolchainRoot) -or -not (Test-Path (Join-Path $toolchainRoot 'bin\arm-none-eabi-gcc.exe'))) {
    throw "arm-none-eabi-gcc not found. Install ARM GNU Toolchain on PATH, install OpenMV IDE, or pass -ToolchainRoot <dir>."
}

# 2026-12-06, verified experimentally: this bundled Qt Creator GCC 14.3.1 cannot
# pass a non-ASCII install prefix to its own ld.exe -- the child process gets a
# mangled path and the link dies with "cannot find .../thumb/v7-m/nofp/crti.o"
# and "cannot find -lgcc / -lc_nano". Compilation is unaffected (cc1 handles the
# Unicode command line) and ld itself is fine with non-ASCII *input* paths (the
# -T linker script and the .o files), so only the toolchain prefix must be ASCII.
# Workaround: reach the same toolchain through an ASCII-only directory junction
# under %TEMP%, created on demand and deletable at any time.
if ($toolchainRoot -match '[^\x20-\x7E]') {
    $asciiLink = Join-Path $env:TEMP 'carbot32_arm_toolchain'
    $recreate  = $true
    if (Test-Path -LiteralPath $asciiLink) {
        $linkItem = Get-Item -LiteralPath $asciiLink -Force
        if ($linkItem.LinkType -eq 'Junction' -and (@($linkItem.Target) -contains $toolchainRoot)) {
            $recreate = $false
        } else {
            Remove-Item -LiteralPath $asciiLink -Recurse -Force
        }
    }
    if ($recreate) {
        cmd /c "mklink /J `"$asciiLink`" `"$toolchainRoot`"" | Out-Null
    }
    if (-not (Test-Path (Join-Path $asciiLink 'bin\arm-none-eabi-gcc.exe'))) {
        throw "Could not create the ASCII toolchain junction at $asciiLink"
    }
    Write-Output "toolchain: non-ASCII install path, reached through ASCII junction $asciiLink"
    $toolchainRoot = $asciiLink
}
$toolchain = Join-Path $toolchainRoot 'bin'
$env:PATH = $toolchain + ';' + $env:PATH

$inc = @('USER','src','Libraries/inc','CMSIS/CM3/CoreSupport','CMSIS/CM3/DeviceSupport/ST/STM32F10x')
$flags = @('-mcpu=cortex-m3','-mthumb','-Os','-std=gnu11','-ffunction-sections','-fdata-sections','-DSTM32F10X_HD','-DUSE_STDPERIPH_DRIVER','-Wno-unused-function')
foreach ($dir in $inc) { $flags += '-I' + (Join-Path $root $dir) }

# Source list = collaborator plumbing + OUR USER sources.
# DELIBERATE DIFFERENCE from the 2026-12-05 build.ps1: it compiled src/z_delay.c;
# here USER/z_delay.c (the volatile busy-wait fix) is compiled instead, because
# our USER overlay owns that translation unit. Compiling both would duplicate
# tb_delay*(). src/z_delay.c is left in the tree, unreferenced.
$sources = @(
 'CMSIS/CM3/DeviceSupport/ST/STM32F10x/system_stm32f10x.c',
 'Libraries/src/misc.c',
 'Libraries/src/stm32f10x_adc.c',
 'Libraries/src/stm32f10x_dma.c',
 'Libraries/src/stm32f10x_exti.c',
 'Libraries/src/stm32f10x_flash.c',
 'Libraries/src/stm32f10x_gpio.c',
 'Libraries/src/stm32f10x_i2c.c',
 'Libraries/src/stm32f10x_iwdg.c',
 'Libraries/src/stm32f10x_rcc.c',
 'Libraries/src/stm32f10x_spi.c',
 'Libraries/src/stm32f10x_tim.c',
 'Libraries/src/stm32f10x_usart.c',
 'Libraries/src/stm32f10x_wwdg.c',
 'src/z_action.c','src/z_adc.c','src/z_global.c',
 'src/z_gpio.c','src/z_kinematics.c','src/z_ps2.c','src/z_rcc.c',
 'src/z_timer.c','src/z_usart.c','src/z_w25q64.c',
 'USER/z_delay.c',
 'USER/stm32f10x_it.c',
 'USER/z_sensor.c',
 'USER/z_fan.c','USER/z_lift.c','USER/z_ultrasonic.c',
 'USER/car_forward_calibration.c',
 'USER/z_encoder.c',
 'USER/z_main.c'
)

$objects = @()
foreach ($source in $sources) {
    $name = ($source -replace '[/\\]', '_') + '.o'
    $obj  = Join-Path $out $name
    & arm-none-eabi-gcc @flags -c (Join-Path $root $source) -o $obj
    if ($LASTEXITCODE -ne 0) { Write-Output "BUILD FAILED (native exit $LASTEXITCODE)"; return }
    $objects += $obj
}

$startup    = Join-Path $root 'Libraries/Startup/TrueSTUDIO/startup_stm32f10x_hd.s'
$startupObj = Join-Path $out 'startup_stm32f10x_hd.o'
& arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -x assembler-with-cpp -c $startup -o $startupObj
if ($LASTEXITCODE -ne 0) { Write-Output "BUILD FAILED (native exit $LASTEXITCODE)"; return }
$objects += $startupObj

$name = 'car_vision_encoder_bt_pb67_20261225'
$elf  = Join-Path $out ($name + '.elf')
$hex  = Join-Path $out ($name + '.hex')
$bin  = Join-Path $out ($name + '.bin')

$link = @('-mcpu=cortex-m3','-mthumb','-Os','-Wl,--gc-sections','-Wl,--print-memory-usage',
          '-T',(Join-Path $root 'GCC_BUILD/stm32f103c8.ld'),'-specs=nano.specs','-specs=nosys.specs',
          '-o',$elf) + $objects + @('-lm')
& arm-none-eabi-gcc @link
if ($LASTEXITCODE -ne 0) { Write-Output "BUILD FAILED (native exit $LASTEXITCODE)"; return }

& arm-none-eabi-objcopy -O ihex   $elf $hex
if ($LASTEXITCODE -ne 0) { Write-Output "BUILD FAILED (native exit $LASTEXITCODE)"; return }
& arm-none-eabi-objcopy -O binary $elf $bin
if ($LASTEXITCODE -ne 0) { Write-Output "BUILD FAILED (native exit $LASTEXITCODE)"; return }

Write-Output '--- arm-none-eabi-size ---'
& arm-none-eabi-size $elf
Write-Output '--- artifacts ---'
Get-Item $elf,$hex,$bin | ForEach-Object { Write-Output ("{0}  {1} B  sha256 {2}" -f $_.Name, $_.Length, (Get-FileHash $_.FullName -Algorithm SHA256).Hash) }
Write-Output $hex
