param(
    [string]$PortName = 'COM14',
    [int]$BaudRate = 115200,
    [int]$DurationSeconds = 8
)
$ErrorActionPreference = 'Stop'
$taskOutputDirectory = Join-Path $PSScriptRoot ('interface-' + [DateTime]::UtcNow.ToString('yyyyMMdd-HHmmss') + 'Z')
New-Item -ItemType Directory -Path $taskOutputDirectory | Out-Null
$taskSerial = [System.IO.Ports.SerialPort]::new($PortName, $BaudRate, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$taskSerial.DtrEnable = $false
$taskSerial.RtsEnable = $false
$taskSerial.Handshake = [System.IO.Ports.Handshake]::None
$taskSerial.ReadTimeout = 250
$taskBuffer = [byte[]]::new(4096)
$taskBytes = [System.IO.MemoryStream]::new()
$taskStartedUtc = [DateTime]::UtcNow.ToString('o')
try {
    $taskSerial.Open()
    [ordered]@{ event='capture_started'; port=$PortName; duration_seconds=$DurationSeconds; output_directory=$taskOutputDirectory; application_bytes_written=0 } | ConvertTo-Json -Compress | Write-Output
    $taskWatch = [System.Diagnostics.Stopwatch]::StartNew()
    while ($taskWatch.Elapsed.TotalSeconds -lt $DurationSeconds) {
        $taskWaiting = $taskSerial.BytesToRead
        if ($taskWaiting -gt 0) {
            $taskRead = $taskSerial.Read($taskBuffer, 0, [Math]::Min($taskWaiting, $taskBuffer.Length))
            $taskBytes.Write($taskBuffer, 0, $taskRead)
        } else {
            Start-Sleep -Milliseconds 20
        }
    }
} finally {
    if ($taskSerial.IsOpen) { $taskSerial.Close() }
    $taskSerial.Dispose()
}
$taskData = $taskBytes.ToArray()
$taskBytes.Dispose()
[IO.File]::WriteAllBytes((Join-Path $taskOutputDirectory 'serial-raw.bin'), $taskData)
$taskText = [Text.Encoding]::UTF8.GetString($taskData)
[IO.File]::WriteAllText((Join-Path $taskOutputDirectory 'serial-raw.txt'), $taskText, [Text.UTF8Encoding]::new($false))
$taskLines = @($taskText -split '\r?\n' | Where-Object { $_.Length -gt 0 })
$taskSummary = [ordered]@{
    started_utc = $taskStartedUtc
    port = $PortName
    baud = $BaudRate
    duration_seconds = $DurationSeconds
    dtr_asserted = $false
    rts_asserted = $false
    application_bytes_written = 0
    bytes_received = $taskData.Length
    nonempty_lines = $taskLines.Count
    first_lines = @($taskLines | Select-Object -First 4)
    last_lines = @($taskLines | Select-Object -Last 4)
    output_directory = $taskOutputDirectory
}
$taskJson = $taskSummary | ConvertTo-Json -Depth 5
[IO.File]::WriteAllText((Join-Path $taskOutputDirectory 'capture-metadata.json'), $taskJson, [Text.UTF8Encoding]::new($false))
$taskJson
