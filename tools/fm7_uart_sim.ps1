param(
    [Parameter(Mandatory=$true)]
    [string]$Port,

    [int]$Baud = 115200
)

$SOF = 0x7E
$T_STATUS = 0x01
$T_CMD = 0x10
$T_ACK = 0x11
$T_CYCLE_META = 0x20
$T_CYCLE_STEP = 0x21
$T_PROG_DEF = 0x22

$C_START = 1
$C_STOP = 2
$C_PAUSE = 3
$C_ADVANCE = 4
$C_SELECT_PROG = 5
$C_CLEAR_ALARM = 6
$C_SET_OUTPUT = 7
$C_PING = 8

$alarmNames = @("NONE","LEVEL SENSOR","OVER TEMP","TEMP WATCHDOG","FILL WATCHDOG","VFD FAULT","DOOR FAULT","DRAIN FAULT","SERVICE DUE")
$emuState = [ordered]@{
    state = 0
    alarm = 0
    program = 1
    cycleType = 0
    cycleIdx = 0
    cycleTotal = 0
    step = 0
    stepTotal = 0
    cycleLib = 0
    motorDir = 0
    levelCm = 0
    tempF = 72
    rpm = 0
    rpmTarget = 0
    stepSecsLeft = 0
    totalSecsLeft = 0
    levelRaw = 0
    tempRaw = 1638
    outputs = 0
    inputs = 1
    flags = 2
    progress = 0
}

function Get-Crc16 {
    param([byte[]]$Data)
    $crc = [uint16]0xFFFF
    foreach ($b in $Data) {
        $crc = $crc -bxor ([uint16]($b -shl 8))
        for ($i = 0; $i -lt 8; $i++) {
            if (($crc -band 0x8000) -ne 0) {
                $crc = (($crc -shl 1) -bxor 0x1021) -band 0xFFFF
            } else {
                $crc = ($crc -shl 1) -band 0xFFFF
            }
        }
    }
    return [uint16]$crc
}

function Write-Fm7Frame {
    param(
        [System.IO.Ports.SerialPort]$Serial,
        [byte]$Type,
        [byte[]]$Payload = @()
    )
    $length = $Payload.Length
    $body = New-Object byte[] ($length + 2)
    $body[0] = [byte]$length
    $body[1] = $Type
    if ($length -gt 0) {
        [Array]::Copy($Payload, 0, $body, 2, $length)
    }
    $crc = Get-Crc16 $body
    $frame = New-Object byte[] ($length + 5)
    $frame[0] = $SOF
    [Array]::Copy($body, 0, $frame, 1, $body.Length)
    $frame[$length + 3] = [byte]($crc -shr 8)
    $frame[$length + 4] = [byte]($crc -band 0xFF)
    $Serial.Write($frame, 0, $frame.Length)
}

function Get-Fm7StatusPayload {
    $p = New-Object byte[] 30
    $p[0] = [byte]$emuState.state
    $p[1] = [byte]$emuState.alarm
    $p[2] = [byte]$emuState.program
    $p[3] = [byte]$emuState.cycleType
    $p[4] = [byte]$emuState.cycleIdx
    $p[5] = [byte]$emuState.cycleTotal
    $p[6] = [byte]$emuState.step
    $p[7] = [byte]$emuState.stepTotal
    $p[8] = [byte]$emuState.cycleLib
    $p[9] = [byte]$emuState.motorDir
    $p[10] = [byte]$emuState.levelCm
    $p[11] = [byte]$emuState.tempF
    [BitConverter]::GetBytes([uint16]$emuState.rpm).CopyTo($p, 12)
    [BitConverter]::GetBytes([uint16]$emuState.rpmTarget).CopyTo($p, 14)
    [BitConverter]::GetBytes([uint16]$emuState.stepSecsLeft).CopyTo($p, 16)
    [BitConverter]::GetBytes([uint16]$emuState.totalSecsLeft).CopyTo($p, 18)
    [BitConverter]::GetBytes([uint16]$emuState.levelRaw).CopyTo($p, 20)
    [BitConverter]::GetBytes([uint16]$emuState.tempRaw).CopyTo($p, 22)
    [BitConverter]::GetBytes([uint16]$emuState.outputs).CopyTo($p, 24)
    [BitConverter]::GetBytes([uint16]$emuState.inputs).CopyTo($p, 26)
    $p[28] = [byte]$emuState.flags
    $p[29] = [byte]$emuState.progress
    return $p
}

function Print-Help {
    Write-Host @"
Commands:
  status                 print emulator status
  start | stop | pause   machine commands
  advance                advance cycle
  prog <1..30>           select program
  alarm <1..8>           inject alarm
  clear                  clear alarm
  ping                   send ping command
  help                   show commands
  quit                   exit
"@
}

$serial = New-Object System.IO.Ports.SerialPort
$serial.PortName = $Port
$serial.BaudRate = $Baud
$serial.DataBits = 8
$serial.Parity = [System.IO.Ports.Parity]::None
$serial.StopBits = [System.IO.Ports.StopBits]::One
$serial.ReadTimeout = 50
$serial.WriteTimeout = 100

$rxBuffer = New-Object System.Collections.Generic.List[byte]

Register-ObjectEvent -InputObject $serial -EventName DataReceived -SourceIdentifier FM7SerialData -Action {
    try {
        $count = $serial.BytesToRead
        $bytes = New-Object byte[] $count
        $serial.Read($bytes, 0, $count)
        foreach ($b in $bytes) {
            $rxBuffer.Add([byte]$b)
        }

        while ($rxBuffer.Count -ge 5) {
            $sof = $rxBuffer.IndexOf([byte]$SOF)
            if ($sof -lt 0) { $rxBuffer.Clear(); break }
            if ($sof -gt 0) { $rxBuffer.RemoveRange(0, $sof) }
            if ($rxBuffer.Count -lt 5) { break }
            $length = $rxBuffer[0 + 1]
            if ($length -gt 32) { $rxBuffer.RemoveAt(0); continue }
            $total = $length + 5
            if ($rxBuffer.Count -lt $total) { break }
            $frame = New-Object byte[] $total
            $rxBuffer.CopyTo(0, $frame, 0, $total)
            $rxBuffer.RemoveRange(0, $total)
            $body = New-Object byte[] ($length + 2)
            [Array]::Copy($frame, 1, $body, 0, $body.Length)
            $crc = Get-Crc16 $body
            $received = (($frame[$total - 2] -shl 8) -bor $frame[$total - 1])
            if ($received -ne $crc) {
                Write-Host "[RX] CRC error"
                continue
            }
            $type = $frame[2]
            $payload = New-Object byte[] $length
            if ($length -gt 0) { [Array]::Copy($frame, 3, $payload, 0, $length) }
            switch ($type) {
                $T_STATUS { Write-Host "[RX] unexpected T_STATUS" }
                $T_CMD {
                    if ($payload.Length -eq 2) {
                        $command = $payload[0]
                        $argument = $payload[1]
                        Write-Host "[RX] command=$command argument=$argument"
                        switch ($command) {
                            $C_START { if ($emuState.alarm -eq 0) { $emuState.state = 1 } }
                            $C_STOP { $emuState.state = 0; $emuState.progress = 0 }
                            $C_PAUSE { if ($emuState.state -eq 1) { $emuState.state = 2 } }
                            $C_ADVANCE { if ($emuState.state -eq 1) { $emuState.cycleIdx = [Math]::Min($emuState.cycleIdx + 1, [Math]::Max(1, $emuState.cycleTotal)) } }
                            $C_SELECT_PROG { if ($emuState.state -eq 0) { $emuState.program = $argument } }
                            $C_CLEAR_ALARM { $emuState.alarm = 0; $emuState.state = 0 }
                            $C_SET_OUTPUT {
                                $output = $argument -shr 1
                                $on = $argument -band 1
                                if ($output -ge 0 -and $output -le 11) {
                                    if ($on -ne 0) { $emuState.outputs = $emuState.outputs -bor (1 -shl $output) }
                                    else { $emuState.outputs = $emuState.outputs -band (-bnot (1 -shl $output)) }
                                }
                            }
                        }
                    }
                }
                $T_ACK { Write-Host "[RX] ACK" }
                $T_CYCLE_META { Write-Host "[RX] CYCLE_META $($payload -join ' ')" }
                $T_CYCLE_STEP { Write-Host "[RX] CYCLE_STEP $($payload -join ' ')" }
                $T_PROG_DEF { Write-Host "[RX] PROG_DEF $($payload -join ' ')" }
                default { Write-Host "[RX] unknown type=$type payload=$($payload -join ' ')" }
            }
        }
    } catch {
        Write-Host "[RX] $($_.Exception.Message)"
    }
}

Add-Type -AssemblyName System.Windows.Forms -ErrorAction Stop
$timer = New-Object System.Windows.Forms.Timer
$timer.Interval = 200
$timer.add_Tick({
    Write-Fm7Frame -Serial $serial -Type $T_STATUS -Payload (Get-Fm7StatusPayload)
})

try {
    $serial.Open()
    $timer.Start()
    Write-Host "FM7 UART emulator on $Port at $Baud baud"
    Print-Help

    while ($true) {
        $line = Read-Host ">"
        if (-not $line) { continue }
        $parts = $line.Trim().Split()
        $command = $parts[0].ToLowerInvariant()
        switch ($command) {
            "help" { Print-Help }
            "status" {
                $alarmText = if ($emuState.alarm -lt $alarmNames.Length) { $alarmNames[$emuState.alarm] } else { $emuState.alarm }
                Write-Host "state=$($emuState.state) alarm=$alarmText program=$($emuState.program) cycle=$($emuState.cycleIdx)/$($emuState.cycleTotal) step=$($emuState.step)/$($emuState.stepTotal) rpm=$($emuState.rpm)/$($emuState.rpmTarget) level=$($emuState.levelCm) temp=$($emuState.tempF) outputs=0x$('{0:X4}' -f $emuState.outputs)"
            }
            "start" { Write-Fm7Frame $serial $T_CMD ([byte[]]@($C_START,0)) }
            "stop" { Write-Fm7Frame $serial $T_CMD ([byte[]]@($C_STOP,0)) }
            "pause" { Write-Fm7Frame $serial $T_CMD ([byte[]]@($C_PAUSE,0)) }
            "advance" { Write-Fm7Frame $serial $T_CMD ([byte[]]@($C_ADVANCE,0)) }
            "prog" {
                if ($parts.Count -eq 2) {
                    $emuState.program = [int]$parts[1]
                    Write-Fm7Frame $serial $T_CMD ([byte[]]@($C_SELECT_PROG,[byte]$emuState.program))
                }
            }
            "alarm" {
                if ($parts.Count -eq 2) {
                    $alarm = [int]$parts[1]
                    if ($alarm -ge 1 -and $alarm -lt $alarmNames.Length) {
                        $emuState.alarm = $alarm
                        $emuState.state = 4
                        Write-Host "[EMU] injected alarm $alarm`: $($alarmNames[$alarm])"
                    }
                }
            }
            "clear" { Write-Fm7Frame $serial $T_CMD ([byte[]]@($C_CLEAR_ALARM,0)) }
            "ping" { Write-Fm7Frame $serial $T_CMD ([byte[]]@($C_PING,0)) }
            "quit" { break }
            "exit" { break }
            default { Write-Host "Unknown command (type help)" }
        }
    }
} finally {
    $timer.Stop()
    $timer.Dispose()
    Unregister-Event -SourceIdentifier FM7SerialData -ErrorAction SilentlyContinue
    if ($serial.IsOpen) { $serial.Close() }
    $serial.Dispose()
}
