$ErrorActionPreference = 'Stop'

# Read the selected project's actual GDB port so the check follows launch.json.
$projectRoot = Split-Path -Parent $PSScriptRoot
$launchPath = Join-Path $projectRoot '.vscode/launch.json'
$launch = Get-Content -LiteralPath $launchPath -Raw -Encoding UTF8 | ConvertFrom-Json
$targets = @($launch.configurations | Where-Object type -eq 'stlinkgdbtarget')
if ($targets.Count -ne 1) {
    throw 'Expected one ST-Link debug configuration in launch.json.'
}
$debugPort = [int]$targets[0].serverPort

# Bind without listening, then release. An occupied or excluded port fails here.
$probeSocket = New-Object System.Net.Sockets.Socket(
    [System.Net.Sockets.AddressFamily]::InterNetwork,
    [System.Net.Sockets.SocketType]::Stream,
    [System.Net.Sockets.ProtocolType]::Tcp
)
try {
    $probeSocket.ExclusiveAddressUse = $true
    $probeSocket.Bind((New-Object System.Net.IPEndPoint([System.Net.IPAddress]::Any, $debugPort)))
} catch {
    throw "ST-Link TCP port $debugPort is occupied or unavailable. Close the previous debug session or choose another serverPort."
} finally {
    $probeSocket.Dispose()
}
Write-Host "ST-Link TCP port $debugPort is available."
