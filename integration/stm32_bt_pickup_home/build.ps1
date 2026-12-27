param([string]$Project = (Join-Path $PSScriptRoot '../../stm32_firmware_project'))
$ErrorActionPreference='Stop'
$oldPath=$env:Path
$armCmd = Get-Command arm-none-eabi-gcc -ErrorAction SilentlyContinue
if ($armCmd) {
    $env:Path=(Split-Path $armCmd.Source) + ";" + $oldPath
} elseif (Test-Path "$env:TEMP\carbot32_arm_toolchain\bin\arm-none-eabi-gcc.exe") {
    $env:Path="$env:TEMP\carbot32_arm_toolchain\bin;" + $oldPath
} else {
    cmd /c "mklink /J `"$env:TEMP\carbot32_arm_toolchain`" `"D:\捡球机器人\openmvide\share\qtcreator\arm`"" | Out-Null
    $env:Path="$env:TEMP\carbot32_arm_toolchain\bin;" + $oldPath
}
Push-Location $PSScriptRoot
try {
    $dev="$Project/CMSIS/CM3/DeviceSupport/ST/STM32F10x"
    $core="$Project/CMSIS/CM3/CoreSupport"
    & arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -Os -std=gnu11 -ffunction-sections -fdata-sections -DSTM32F10X_HD -DUSE_STDPERIPH_DRIVER -I. "-I$Project/USER" "-I$dev" "-I$core" -I../stm32_vision "-I$Project/Libraries/inc" main.c status_led.c continuous.c pose2d.c bt_cmd.c fan.c lift.c ir_counter.c search.c imu_uart.c "$Project/Libraries/src/stm32f10x_usart.c" "$Project/Libraries/src/misc.c" approach.c motor.c range.c car_forward_calibration.c encoder_front.c "$Project/Libraries/src/stm32f10x_tim.c" "$Project/Libraries/src/stm32f10x_gpio.c" "$Project/Libraries/src/stm32f10x_rcc.c" target_manager.c ../stm32_vision/vision_rx.c "$dev/system_stm32f10x.c" "$Project/Libraries/Startup/TrueSTUDIO/startup_stm32f10x_hd.s" "-T$Project/GCC_BUILD/stm32f103c8.ld" '-Wl,--gc-sections' '-specs=nano.specs' '-specs=nosys.specs' -lm -o bt_pickup_home.elf
    if ($LASTEXITCODE) { throw 'Link failed' }
    & arm-none-eabi-objcopy -O ihex bt_pickup_home.elf bt_pickup_home.hex
    if ($LASTEXITCODE) { throw 'HEX export failed' }
    & arm-none-eabi-size bt_pickup_home.elf
} finally { $env:Path=$oldPath; Pop-Location }
