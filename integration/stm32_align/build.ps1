param([string]$Project = (Join-Path $PSScriptRoot '../../stm32_firmware_project'))
$ErrorActionPreference='Stop'
$oldPath=$env:Path
$env:Path=(Split-Path (Get-Command arm-none-eabi-gcc).Source) + ";" + $oldPath
Push-Location $PSScriptRoot
try {
    $dev="$Project/CMSIS/CM3/DeviceSupport/ST/STM32F10x"
    $core="$Project/CMSIS/CM3/CoreSupport"
    & arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -Os -std=gnu11 -ffunction-sections -fdata-sections -DSTM32F10X_HD "-I$dev" "-I$core" -I../stm32_vision -I../stm32_target main.c align.c motor.c ../stm32_target/target_manager.c ../stm32_vision/vision_rx.c "$dev/system_stm32f10x.c" "$Project/Libraries/Startup/TrueSTUDIO/startup_stm32f10x_hd.s" "-T$Project/GCC_BUILD/stm32f103c8.ld" '-Wl,--gc-sections' '-specs=nano.specs' '-specs=nosys.specs' -o align_test.elf
    if ($LASTEXITCODE) { throw 'Link failed' }
    & arm-none-eabi-objcopy -O ihex align_test.elf align_test.hex
    if ($LASTEXITCODE) { throw 'HEX export failed' }
    & arm-none-eabi-size align_test.elf
} finally { $env:Path=$oldPath; Pop-Location }

