$ErrorActionPreference='Stop'
Push-Location $PSScriptRoot
$oldPath=$env:Path
try {
    $env:Path=(Split-Path (Get-Command gcc).Source)+';'+$oldPath
    foreach ($test in @('../stm32_target/test_target.c','test_align.c')) {
        $exe="check_$([guid]::NewGuid().ToString('N')).exe"
        try {
            gcc -std=c11 -Wall -Wextra -Werror -I../stm32_target -I../stm32_vision $test align.c motor.c ../stm32_target/target_manager.c ../stm32_vision/vision_rx.c -o $exe
            if ($LASTEXITCODE) { throw 'Compile failed' }
            & "./$exe"
            if ($LASTEXITCODE) { throw 'Test failed' }
        } finally {
            if (Test-Path -LiteralPath $exe) { Remove-Item -LiteralPath $exe }
        }
    }
} finally { $env:Path=$oldPath; Pop-Location }
