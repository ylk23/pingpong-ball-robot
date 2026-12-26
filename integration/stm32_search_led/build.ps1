param([string]$Project = (Join-Path $PSScriptRoot '../../stm32_firmware_project'))
$ErrorActionPreference='Stop'
$oldPath=$env:Path
$env:Path=(Split-Path (Get-Command arm-none-eabi-gcc).Source) + ";" + $oldPath
Push-Location $PSScriptRoot
try {
    $dev="$Project/CMSIS/CM3/DeviceSupport/ST/STM32F10x"
    $core="$Project/CMSIS/CM3/CoreSupport"
    & arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -Os -std=gnu11 -ffunction-sections -fdata-sections -DSTM32F10X_HD -DUSE_STDPERIPH_DRIVER "-I$Project/USER" "-I$dev" "-I$core" -I../stm32_vision -I../stm32_target "-I$Project/Libraries/inc" main.c status_led.c continuous.c search.c imu_uart.c "$Project/Libraries/src/stm32f10x_usart.c" "$Project/Libraries/src/misc.c" approach.c motor.c range.c car_forward_calibration.c encoder_front.c "$Project/Libraries/src/stm32f10x_tim.c" "$Project/Libraries/src/stm32f10x_gpio.c" "$Project/Libraries/src/stm32f10x_rcc.c" ../stm32_target/target_manager.c ../stm32_vision/vision_rx.c "$dev/system_stm32f10x.c" "$Project/Libraries/Startup/TrueSTUDIO/startup_stm32f10x_hd.s" "-T$Project/GCC_BUILD/stm32f103c8.ld" '-Wl,--gc-sections' '-specs=nano.specs' '-specs=nosys.specs' -o search_led_test.elf
    if ($LASTEXITCODE) { throw 'Link failed' }
    & arm-none-eabi-objcopy -O ihex search_led_test.elf search_led_test.hex
    if ($LASTEXITCODE) { throw 'HEX export failed' }
    & arm-none-eabi-size search_led_test.elf
} finally { $env:Path=$oldPath; Pop-Location }

