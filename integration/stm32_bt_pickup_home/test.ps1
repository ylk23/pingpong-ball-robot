$ErrorActionPreference='Stop'
Push-Location $PSScriptRoot
$oldPath=$env:Path
try {
    $env:Path=(Split-Path (Get-Command gcc).Source)+';'+$oldPath
    $exe="check_$([guid]::NewGuid().ToString('N')).exe"
    try {
        gcc -std=c11 -Wall -Wextra -Werror -I. -I../stm32_vision test_bt_pickup_home.c continuous.c pose2d.c bt_cmd.c fan.c lift.c ir_counter.c status_led.c search.c mock_imu.c approach.c motor.c range.c car_forward_calibration.c target_manager.c ../stm32_vision/vision_rx.c -lm -o $exe
        if ($LASTEXITCODE) { throw 'Compile failed' }
        & "./$exe"
        if ($LASTEXITCODE) { throw 'Test failed' }
    } finally {
        if (Test-Path -LiteralPath $exe) { Remove-Item -LiteralPath $exe }
    }
} finally { $env:Path=$oldPath; Pop-Location }
