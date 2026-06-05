param(
    [string]$Port = "COM17",
    [int]$BaudRate = 921600,
    [byte]$PedalTag = 1,
    [string]$OutputDir = "hardware_backup"
)

$ErrorActionPreference = "Stop"

function Get-Fletcher16 {
    param([byte[]]$Data, [int]$Length)

    [int]$sum1 = 0
    [int]$sum2 = 0
    for ($i = 0; $i -lt $Length; $i++) {
        $sum1 = ($sum1 + [int]$Data[$i]) % 255
        $sum2 = ($sum2 + $sum1) % 255
    }
    return [uint16](($sum2 -shl 8) -bor $sum1)
}

function Read-FloatLE {
    param([byte[]]$Data, [int]$Offset)
    return [BitConverter]::ToSingle($Data, $Offset)
}

function Read-Int16LE {
    param([byte[]]$Data, [int]$Offset)
    return [BitConverter]::ToInt16($Data, $Offset)
}

function Get-ByteRange {
    param([byte[]]$Data, [int]$Offset, [int]$Count)
    $result = New-Object byte[] $Count
    [Array]::Copy($Data, $Offset, $result, 0, $Count)
    return $result
}

function Get-LegacyConfigSummary {
    param([byte[]]$Frame)

    [ordered]@{
        payloadType = $Frame[0]
        version = $Frame[1]
        storeToEeprom = $Frame[2]
        pedalTag = $Frame[3]
        pedalStartPosition = $Frame[4]
        pedalEndPosition = $Frame[5]
        maxForce = [Math]::Round((Read-FloatLE $Frame 8), 4)
        preloadForce = [Math]::Round((Read-FloatLE $Frame 12), 4)
        quantityOfControl = $Frame[16]
        relativeForce = @(Get-ByteRange $Frame 17 11)
        relativeTravel = @(Get-ByteRange $Frame 28 11)
        numOfJoystickMapControl = $Frame[39]
        joystickMapOrig = @(Get-ByteRange $Frame 40 11)
        joystickMapMapped = @(Get-ByteRange $Frame 51 11)
        dampingPress = $Frame[62]
        dampingPull = $Frame[63]
        absFrequency = $Frame[64]
        absAmplitude = $Frame[65]
        absPattern = $Frame[66]
        absForceOrTravelBit = $Frame[67]
        lengthPedalA = Read-Int16LE $Frame 68
        lengthPedalB = Read-Int16LE $Frame 70
        lengthPedalD = Read-Int16LE $Frame 72
        lengthPedalCHorizontal = Read-Int16LE $Frame 74
        lengthPedalCVertical = Read-Int16LE $Frame 76
        lengthPedalTravel = Read-Int16LE $Frame 78
        rpmMaxFreq = $Frame[82]
        rpmMinFreq = $Frame[83]
        rpmAmp = $Frame[84]
        bpTriggerValue = $Frame[85]
        bpAmp = $Frame[86]
        bpFreq = $Frame[87]
        bpTrigger = $Frame[88]
        gMulti = $Frame[89]
        gWindow = $Frame[90]
        wsAmp = $Frame[91]
        wsFreq = $Frame[92]
        roadMulti = $Frame[93]
        roadWindow = $Frame[94]
        pidPGain = [Math]::Round((Read-FloatLE $Frame 100), 6)
        pidIGain = [Math]::Round((Read-FloatLE $Frame 104), 6)
        pidDGain = [Math]::Round((Read-FloatLE $Frame 108), 6)
        pidVelocityFeedforwardGain = [Math]::Round((Read-FloatLE $Frame 112), 6)
        mpc0thOrderGain = [Math]::Round((Read-FloatLE $Frame 116), 6)
        mpc1stOrderGain = [Math]::Round((Read-FloatLE $Frame 120), 6)
        mpc2ndOrderGain = [Math]::Round((Read-FloatLE $Frame 124), 6)
        controlStrategy = $Frame[128]
        maxGameOutput = $Frame[129]
        kfModelNoise = $Frame[130]
        kfModelOrder = $Frame[131]
        debugFlags0 = $Frame[132]
        loadcellRatingHalfKg = $Frame[133]
        travelAsJoystickOutput = $Frame[134]
        invertLoadcellReading = $Frame[135]
        invertMotorDirection = $Frame[136]
        spindlePitchMmPerRev = $Frame[137]
        pedalType = $Frame[138]
        stepLossFunctionFlags = $Frame[139]
        kfJoystick = $Frame[140]
        kfModelNoiseJoystick = $Frame[141]
        servoIdleTimeout = $Frame[142]
    }
}

function Find-LegacyConfigFrame {
    param([byte[]]$Data)

    $payloadLen = 140
    $crcOffset = 4 + $payloadLen
    $frameLength = 148

    for ($offset = 0; $offset -le ($Data.Length - 146); $offset++) {
        if ($Data[$offset] -ne 100 -or $Data[$offset + 1] -ne 152) {
            continue
        }

        $crcRead = [uint16]($Data[$offset + $crcOffset] -bor ($Data[$offset + $crcOffset + 1] -shl 8))
        $crcData = New-Object byte[] (4 + $payloadLen)
        [Array]::Copy($Data, $offset, $crcData, 0, $crcData.Length)
        $crcCalc = Get-Fletcher16 $crcData $crcData.Length

        if ($crcRead -eq $crcCalc) {
            $actualLength = [Math]::Min($frameLength, $Data.Length - $offset)
            $frame = New-Object byte[] $actualLength
            [Array]::Copy($Data, $offset, $frame, 0, $actualLength)
            return [ordered]@{
                offset = $offset
                frameLength = $actualLength
                checksum = $crcRead
                frame = $frame
            }
        }
    }

    return $null
}

New-Item -ItemType Directory -Path $OutputDir -Force | Out-Null

$header = [byte[]](110, 152, 0, $PedalTag)
$action = [byte[]](0, 0, 0, 1, 0, 128, 0, 0, 0, 0, 0, 0)
$crcInput = $header + $action
$crc = Get-Fletcher16 $crcInput $crcInput.Length
$crcLow = [byte]($crc -band 0xFF)
$crcHigh = [byte](($crc -shr 8) -band 0xFF)
$request = $crcInput + [byte[]]($crcLow, $crcHigh)

$requestPath = Join-Path $OutputDir "com17_legacy_config_request.bin"
$responsePath = Join-Path $OutputDir "com17_legacy_config_response.bin"
$framePath = Join-Path $OutputDir "com17_legacy_config_frame.bin"
$summaryPath = Join-Path $OutputDir "com17_legacy_config_summary.json"

[IO.File]::WriteAllBytes($requestPath, $request)

$serial = [System.IO.Ports.SerialPort]::new($Port, $BaudRate, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$serial.ReadTimeout = 50
$serial.WriteTimeout = 500
$serial.DtrEnable = $false
$serial.RtsEnable = $false

$memory = [System.IO.MemoryStream]::new()
try {
    $serial.Open()
    Start-Sleep -Milliseconds 100
    $serial.DiscardInBuffer()
    $serial.DiscardOutBuffer()
    $serial.Write($request, 0, $request.Length)

    $deadline = [DateTime]::UtcNow.AddMilliseconds(1500)
    $buffer = New-Object byte[] 4096
    while ([DateTime]::UtcNow -lt $deadline) {
        $available = $serial.BytesToRead
        if ($available -gt 0) {
            $toRead = [Math]::Min($available, $buffer.Length)
            $read = $serial.Read($buffer, 0, $toRead)
            if ($read -gt 0) {
                $memory.Write($buffer, 0, $read)
            }
        } else {
            Start-Sleep -Milliseconds 20
        }
    }
}
finally {
    if ($serial.IsOpen) {
        $serial.Close()
    }
    $serial.Dispose()
}

$response = $memory.ToArray()
[IO.File]::WriteAllBytes($responsePath, $response)

$match = Find-LegacyConfigFrame $response
$result = [ordered]@{
    port = $Port
    baudRate = $BaudRate
    pedalTag = $PedalTag
    requestLength = $request.Length
    requestHex = ($request | ForEach-Object { $_.ToString("X2") }) -join " "
    responseLength = $response.Length
    matchedLegacyConfig = $false
    files = [ordered]@{
        request = (Resolve-Path $requestPath).Path
        response = (Resolve-Path $responsePath).Path
    }
}

if ($null -ne $match) {
    [IO.File]::WriteAllBytes($framePath, [byte[]]$match.frame)
    $result.matchedLegacyConfig = $true
    $result.frameOffset = $match.offset
    $result.frameLength = $match.frameLength
    $result.checksum = $match.checksum
    $result.summary = Get-LegacyConfigSummary ([byte[]]$match.frame)
    $result.files.frame = (Resolve-Path $framePath).Path
}

$result | ConvertTo-Json -Depth 8 | Set-Content -Path $summaryPath -Encoding UTF8
Get-Content -Path $summaryPath
