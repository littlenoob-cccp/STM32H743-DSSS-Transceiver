param([string]$Compiler = "gcc")
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
$dest = "build/host-tests"

function Test-Program([string]$project, [string]$test, [string[]]$sources = @()) {
    $projectPath = "firmware/$project"
    $exe = Join-Path $dest "$test.exe"
    $files = @((Join-Path $projectPath "Tests/$test.c"))
    foreach ($src in $sources) { $files += Join-Path $projectPath "Core/Src/$src.c" }
    & $Compiler -std=c11 -O2 -Wall -Wextra "-I$projectPath/Core/Inc" @files -lm -o $exe
    if ($LASTEXITCODE -ne 0) { throw "Build failed: $test" }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw "Test failed: $test" }
}

Push-Location -LiteralPath $root
try {
    # Relative input/output paths also work with Windows GCC when the
    # repository's parent directory contains non-ASCII characters.
    New-Item -ItemType Directory -Path $dest -Force | Out-Null
    Test-Program tx test_tx_switch
    Test-Program tx test_tx_waveform @("tx_waveform")
    $dsp = @("rx_tracking", "rx_dsp", "rx_predictor", "rx_ramp")
    Test-Program rx test_rx_tracking $dsp
    Test-Program rx test_rx_dsp $dsp
    Test-Program rx test_rx_pn_filter ($dsp + @("rx_pn_filter"))
    Test-Program rx test_rx_pn_clock ($dsp + @("rx_pn_filter", "rx_pn_clock"))
    Test-Program rx test_tjc_lock_protocol
    Test-Program rx test_ad9834_control
    Write-Host "All host tests passed."
} finally {
    Pop-Location
}
