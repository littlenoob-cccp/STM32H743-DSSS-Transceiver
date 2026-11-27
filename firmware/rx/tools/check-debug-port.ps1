$ErrorActionPreference = 'Stop'
$ports = @(42440, 42442, 42444)
foreach ($port in $ports) {
    $listener = [System.Net.Sockets.TcpListener]::new([Net.IPAddress]::Loopback, $port)
    try { $listener.Start() }
    catch { throw "RX debug port $port is occupied or unavailable. Resolve conflict before launching." }
    finally { $listener.Stop() }
}
Write-Output 'RX debug ports 42440/42442/42444 available.'
