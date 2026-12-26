$ErrorActionPreference='Stop'
Push-Location $PSScriptRoot
$oldPath=$env:Path
$exe="check_$([guid]::NewGuid().ToString('N')).exe"
try {
    $env:Path=(Split-Path (Get-Command gcc).Source)+';'+$oldPath
    gcc -std=c11 -Wall -Wextra -Werror -I../stm32_vision test_target.c target_manager.c ../stm32_vision/vision_rx.c -o $exe
    if ($LASTEXITCODE) { throw 'Compile failed' }
    & "./$exe"
    if ($LASTEXITCODE) { throw 'Test failed' }
} finally {
    if (Test-Path -LiteralPath $exe) { Remove-Item -LiteralPath $exe }
    $env:Path=$oldPath
    Pop-Location
}
