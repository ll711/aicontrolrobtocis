param(
    [string]$PortName = 'COM14',
    [int]$BaudRate = 115200,
    [ValidateRange(60, 180)][int]$MinimumDurationSeconds = 60,
    [ValidateRange(60, 180)][int]$MaximumDurationSeconds = 180
)

$ErrorActionPreference = 'Stop'
if ($MinimumDurationSeconds -gt $MaximumDurationSeconds) {
    throw 'MinimumDurationSeconds must not exceed MaximumDurationSeconds.'
}
$taskTailSeconds = 3.0

# Pure timing decision, separated so it can be checked without opening a port.
# The maximum duration takes priority when a late signal leaves less than 3s.
function Get-CaptureFinishReason {
    param(
        [double]$ElapsedSeconds,
        [AllowNull()][Nullable[double]]$StopObservedAtSeconds,
        [double]$MinimumSeconds,
        [double]$MaximumSeconds,
        [double]$TailSeconds
    )
    if ($ElapsedSeconds -ge $MaximumSeconds) {
        if ($null -eq $StopObservedAtSeconds) {
            return 'maximum_duration_without_stop_signal'
        }
        return 'maximum_duration_after_stop_signal'
    }
    if ($null -ne $StopObservedAtSeconds) {
        $taskRequestedEnd = [Math]::Max($MinimumSeconds, [double]$StopObservedAtSeconds + $TailSeconds)
        if ($ElapsedSeconds -ge $taskRequestedEnd) {
            return 'stop_signal_minimum_and_tail_satisfied'
        }
    }
    return $null
}

$taskOutputDirectory = Join-Path $PSScriptRoot ('interface-' + [DateTime]::UtcNow.ToString('yyyyMMdd-HHmmss') + 'Z')
# Do not reuse a directory or an old stop signal if two launches collide.
New-Item -ItemType Directory -Path $taskOutputDirectory -ErrorAction Stop | Out-Null
$taskRawPath = Join-Path $taskOutputDirectory 'serial-raw.bin'
$taskTextPath = Join-Path $taskOutputDirectory 'serial-raw.txt'
$taskStopSignalPath = Join-Path $taskOutputDirectory 'stop-requested.txt'
$taskMetadataPath = Join-Path $taskOutputDirectory 'capture-metadata.json'
$taskStartedUtc = [DateTime]::UtcNow.ToString('o')
$taskOpenedUtc = $null
$taskEndedUtc = $null
$taskRecordingEndedUtc = $null
$taskRecordingElapsedSeconds = 0.0
$taskSerial = $null
$taskRawStream = $null
$taskWatch = $null
$taskSerialClosed = $true
$taskStopObservedAtSeconds = $null
$taskStopObservedUtc = $null
$taskBytesReceived = [long]0
$taskFinishReason = 'interrupted_or_terminated'
$taskExceptions = [System.Collections.Generic.List[string]]::new()
$taskBuffer = [byte[]]::new(4096)

try {
    # Persist each read immediately; do not keep the only raw copy in memory.
    $taskRawStream = [IO.FileStream]::new($taskRawPath, [IO.FileMode]::CreateNew, [IO.FileAccess]::Write, [IO.FileShare]::Read)
    $taskSerial = [System.IO.Ports.SerialPort]::new($PortName, $BaudRate, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
    $taskSerial.DtrEnable = $false
    $taskSerial.RtsEnable = $false
    $taskSerial.Handshake = [System.IO.Ports.Handshake]::None
    $taskSerial.ReadTimeout = 250
    $taskSerial.Open()
    $taskSerialClosed = $false
    $taskOpenedUtc = [DateTime]::UtcNow.ToString('o')
    $taskWatch = [System.Diagnostics.Stopwatch]::StartNew()
    [ordered]@{
        event = 'capture_started'
        port = $PortName
        minimum_duration_seconds = $MinimumDurationSeconds
        maximum_duration_seconds = $MaximumDurationSeconds
        tail_after_stop_signal_seconds = $taskTailSeconds
        output_directory = $taskOutputDirectory
        stop_signal_path = $taskStopSignalPath
        application_bytes_written = 0
    } | ConvertTo-Json -Compress | Write-Output

    while ($true) {
        # Use monotonic observed time, not the file's creation/modification time.
        if ($null -eq $taskStopObservedAtSeconds -and (Test-Path -LiteralPath $taskStopSignalPath -PathType Leaf)) {
            $taskStopObservedAtSeconds = $taskWatch.Elapsed.TotalSeconds
            $taskStopObservedUtc = [DateTime]::UtcNow.ToString('o')
        }
        $taskDecision = Get-CaptureFinishReason -ElapsedSeconds $taskWatch.Elapsed.TotalSeconds -StopObservedAtSeconds $taskStopObservedAtSeconds -MinimumSeconds $MinimumDurationSeconds -MaximumSeconds $MaximumDurationSeconds -TailSeconds $taskTailSeconds
        if ($null -ne $taskDecision) {
            $taskFinishReason = $taskDecision
            break
        }
        $taskWaiting = $taskSerial.BytesToRead
        if ($taskWaiting -gt 0) {
            $taskRead = $taskSerial.Read($taskBuffer, 0, [Math]::Min($taskWaiting, $taskBuffer.Length))
            $taskBytesReceived += $taskRead
            $taskRawStream.Write($taskBuffer, 0, $taskRead)
            $taskRawStream.Flush()
        } else {
            Start-Sleep -Milliseconds 20
        }
    }
} catch {
    $taskFinishReason = 'exception'
    $taskExceptions.Add('capture: ' + $_.Exception.ToString())
} finally {
    # Finalisation also runs on a terminating PowerShell interruption where possible.
    # A forced process/OS termination cannot guarantee metadata; streamed bin survives
    # to the extent already written to the host filesystem.
    # Tail/minimum coverage excludes time spent closing/disposal after reads stop.
    $taskRecordingEndedUtc = [DateTime]::UtcNow.ToString('o')
    if ($null -ne $taskWatch) { $taskRecordingElapsedSeconds = $taskWatch.Elapsed.TotalSeconds }
    if ($null -ne $taskSerial) {
        try {
            if ($taskSerial.IsOpen) { $taskSerial.Close() }
            $taskSerialClosed = -not $taskSerial.IsOpen
        } catch {
            $taskSerialClosed = $false
            $taskExceptions.Add('serial close: ' + $_.Exception.ToString())
        }
        try {
            $taskSerial.Dispose()
            $taskSerialClosed = $true
        } catch {
            $taskExceptions.Add('serial dispose: ' + $_.Exception.ToString())
        }
    }
    if ($null -ne $taskWatch) { $taskWatch.Stop() }
    $taskEndedUtc = [DateTime]::UtcNow.ToString('o')
    if ($null -ne $taskRawStream) {
        try { $taskRawStream.Flush() } catch { $taskExceptions.Add('raw flush: ' + $_.Exception.ToString()) }
        try { $taskRawStream.Dispose() } catch { $taskExceptions.Add('raw dispose: ' + $_.Exception.ToString()) }
    }

    $taskActualSeconds = $taskRecordingElapsedSeconds
    $taskTailActualSeconds = if ($null -ne $taskStopObservedAtSeconds) { [Math]::Max(0.0, $taskActualSeconds - [double]$taskStopObservedAtSeconds) } else { $null }
    $taskPersistedBytes = [long]0
    $taskLines = @()
    try {
        if (Test-Path -LiteralPath $taskRawPath -PathType Leaf) {
            $taskData = [IO.File]::ReadAllBytes($taskRawPath)
            $taskPersistedBytes = $taskData.LongLength
            $taskText = [Text.Encoding]::UTF8.GetString($taskData)
            [IO.File]::WriteAllText($taskTextPath, $taskText, [Text.UTF8Encoding]::new($false))
            $taskLines = @($taskText -split '\r?\n' | Where-Object { $_.Length -gt 0 })
        }
    } catch {
        $taskExceptions.Add('raw text finalisation: ' + $_.Exception.ToString())
    }
    $taskStopFilePresentAtEnd = $false
    try { $taskStopFilePresentAtEnd = Test-Path -LiteralPath $taskStopSignalPath -PathType Leaf } catch { $taskExceptions.Add('final stop-file check: ' + $_.Exception.ToString()) }
    $taskSummary = [ordered]@{
        started_utc = $taskStartedUtc
        serial_opened_utc = $taskOpenedUtc
        ended_utc = $taskRecordingEndedUtc
        serial_closed_utc = if ($taskSerialClosed) { $taskEndedUtc } else { $null }
        port = $PortName
        baud = $BaudRate
        duration_seconds = $taskActualSeconds
        duration_actual_seconds = $taskActualSeconds
        minimum_duration_seconds = $MinimumDurationSeconds
        maximum_duration_seconds = $MaximumDurationSeconds
        minimum_duration_satisfied = ($taskActualSeconds -ge $MinimumDurationSeconds)
        maximum_duration_reached = ($taskActualSeconds -ge $MaximumDurationSeconds)
        maximum_duration_overshoot_seconds = [Math]::Max(0.0, $taskActualSeconds - $MaximumDurationSeconds)
        tail_required_seconds = $taskTailSeconds
        stop_signal_path = $taskStopSignalPath
        stop_signal_observed = ($null -ne $taskStopObservedAtSeconds)
        stop_signal_observed_utc = $taskStopObservedUtc
        stop_signal_observed_elapsed_seconds = $taskStopObservedAtSeconds
        stop_signal_file_present_at_end = $taskStopFilePresentAtEnd
        tail_actual_seconds = $taskTailActualSeconds
        tail_satisfied = (($null -ne $taskTailActualSeconds) -and ($taskTailActualSeconds -ge $taskTailSeconds))
        finish_reason = $taskFinishReason
        dtr_asserted = $false
        rts_asserted = $false
        application_bytes_written = 0
        bytes_received = $taskBytesReceived
        bytes_persisted = $taskPersistedBytes
        raw_written_incrementally = $true
        serial_closed = $taskSerialClosed
        exception = if ($taskExceptions.Count -gt 0) { $taskExceptions -join [Environment]::NewLine } else { $null }
        exceptions = @($taskExceptions.ToArray())
        nonempty_lines = $taskLines.Count
        first_lines = @($taskLines | Select-Object -First 4)
        last_lines = @($taskLines | Select-Object -Last 4)
        output_directory = $taskOutputDirectory
        time_limit_note = 'Monotonic host deadline, polled between bounded serial reads and filesystem writes; host scheduling or I/O can cause overshoot. Maximum deadline wins over a late signal tail.'
    }
    $taskJson = $taskSummary | ConvertTo-Json -Depth 6
    [IO.File]::WriteAllText($taskMetadataPath, $taskJson, [Text.UTF8Encoding]::new($false))
    $taskJson | Write-Output
}
if ($taskExceptions.Count -gt 0 -or -not $taskSerialClosed) { exit 1 }
