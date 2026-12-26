$ErrorActionPreference='Stop'
Push-Location $PSScriptRoot
$oldPath=$env:Path
try {
    $env:Path=(Split-Path (Get-Command gcc).Source)+';'+$oldPath
    foreach ($test in @('test_approach.c','test_continuous.c','test_led.c')) {
        $exe="check_$([guid]::NewGuid().ToString('N')).exe"
        try {
            if ($test -eq 'test_led.c') {
                gcc -std=c11 -Wall -Wextra -Werror -I../stm32_target -I../stm32_vision test_led.c status_led.c -o $exe
            } else {
            gcc -std=c11 -Wall -Wextra -Werror -I../stm32_target -I../stm32_vision $test continuous.c search.c mock_imu.c approach.c motor.c range.c car_forward_calibration.c ../stm32_target/target_manager.c ../stm32_vision/vision_rx.c -o $exe
            }
            if ($LASTEXITCODE) { throw 'Compile failed' }
            & "./$exe"
            if ($LASTEXITCODE) { throw 'Test failed' }
        } finally {
            if (Test-Path -LiteralPath $exe) { Remove-Item -LiteralPath $exe }
        }
    }
} finally { $env:Path=$oldPath; Pop-Location }





