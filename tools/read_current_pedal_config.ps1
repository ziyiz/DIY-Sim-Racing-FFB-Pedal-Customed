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

function Read-UInt32LE {
    param([byte[]]$Data, [int]$Offset)
    return [BitConverter]::ToUInt32($Data, $Offset)
}

function Get-ByteRange {
    param([byte[]]$Data, [int]$Offset, [int]$Count)
    $result = New-Object byte[] $Count
    [Array]::Copy($Data, $Offset, $result, 0, $Count)
    return $result
}

function Get-CurrentConfigSummary {
    param([byte[]]$Frame)

    [ordered]@{
        startOfFrame = ("{0:X2} {1:X2}" -f $Frame[0], $Frame[1])
        payloadType = $Frame[2]
        version = $Frame[3]
        storeToEeprom = $Frame[4]
        pedalTag = $Frame[5]
        pedalStartPosition = $Frame[6]
        pedalEndPosition = $Frame[7]
        maxForce = [Math]::Round((Read-FloatLE $Frame 8), 4)
        preloadForce = [Math]::Round((Read-FloatLE $Frame 12), 4)
        quantityOfControl = $Frame[16]
        relativeForce = @(Get-ByteRange $Frame 17 11)
        relativeTravel = @(Get-ByteRange $Frame 28 11)
        numOfJoystickMapControl = $Frame[39]
        joystickMapOrig = @(Get-ByteRange $Frame 40 11)
        joystickMapMapped = @(Get-ByteRange $Frame 51 11)
        absFrequency = $Frame[62]
        absAmplitude = $Frame[63]
        absPattern = $Frame[64]
        absForceOrTravelBit = $Frame[65]
        lengthPedalA = Read-Int16LE $Frame 66
        lengthPedalB = Read-Int16LE $Frame 68
        lengthPedalD = Read-Int16LE $Frame 70
        lengthPedalCHorizontal = Read-Int16LE $Frame 72
        lengthPedalCVertical = Read-Int16LE $Frame 74
        lengthPedalTravel = Read-Int16LE $Frame 76
        rpmMaxFreq = $Frame[80]
        rpmMinFreq = $Frame[81]
        rpmAmp = $Frame[82]
        bpTriggerValue = $Frame[83]
        bpAmp = $Frame[84]
        bpFreq = $Frame[85]
        bpTrigger = $Frame[86]
        gMulti = $Frame[87]
        gWindow = $Frame[88]
        wsAmp = $Frame[89]
        wsFreq = $Frame[90]
        roadMulti = $Frame[91]
        roadWindow = $Frame[92]
        cvAmp1 = $Frame[93]
        cvFreq1 = $Frame[94]
        cvAmp2 = $Frame[95]
        cvFreq2 = $Frame[96]
        cvAmp3 = $Frame[97]
        cvFreq3 = $Frame[98]
        cvAmp4 = $Frame[99]
        cvFreq4 = $Frame[100]
        maxGameOutput = $Frame[101]
        kfModelNoise = $Frame[102]
        kfModelOrder = $Frame[103]
        debugFlags0 = $Frame[104]
        loadcellRatingHalfKg = $Frame[105]
        travelAsJoystickOutput = $Frame[106]
        invertLoadcellReading = $Frame[107]
        invertMotorDirection = $Frame[108]
        spindlePitchMmPerRev = $Frame[109]
        pedalType = $Frame[110]
        stepLossFunctionFlags = $Frame[111]
        kfJoystick = $Frame[112]
        kfModelNoiseJoystick = $Frame[113]
        servoIdleTimeout = $Frame[114]
        minForceForEffects = $Frame[115]
        configHash = Read-UInt32LE $Frame 116
        endstopDetectionThreshold = $Frame[120]
        virtualPedalMassPercent = $Frame[121]
        virtualPedalDampingPercent = $Frame[122]
        endstopStiffnessKgMm = $Frame[123]
        endstopTravelRangeMm = $Frame[124]
        dampingProgression = $Frame[125]
        coulombFrictionIn0p1N = $Frame[126]
        endOfFrame = ("{0:X2} {1:X2}" -f $Frame[129], $Frame[130])
    }
}

function Find-CurrentConfigFrame {
    param([byte[]]$Data)

    $frameLength = 131
    $crcLength = 127
    $crcOffset = 127

    for ($offset = 0; $offset -le ($Data.Length - $frameLength); $offset++) {
        if ($Data[$offset] -ne 0xAA -or $Data[$offset + 1] -ne 0x55 -or $Data[$offset + 2] -ne 100 -or $Data[$offset + 3] -ne 172) {
            continue
        }

        if ($Data[$offset + $frameLength - 2] -ne 0xAA -or $Data[$offset + $frameLength - 1] -ne 0x56) {
            continue
        }

        $crcRead = [uint16]($Data[$offset + $crcOffset] -bor ($Data[$offset + $crcOffset + 1] -shl 8))
        $crcData = New-Object byte[] $crcLength
        [Array]::Copy($Data, $offset, $crcData, 0, $crcData.Length)
        $crcCalc = Get-Fletcher16 $crcData $crcData.Length

        if ($crcRead -eq $crcCalc) {
            $frame = New-Object byte[] $frameLength
            [Array]::Copy($Data, $offset, $frame, 0, $frameLength)
            return [ordered]@{
                offset = $offset
                frameLength = $frameLength
                checksum = $crcRead
                frame = $frame
            }
        }
    }

    return $null
}

New-Item -ItemType Directory -Path $OutputDir -Force | Out-Null

$header = [byte[]](0xAA, 0x55, 110, 172, 0, $PedalTag)
$action = [byte[]](0, 0, 0, 1, 0, 128, 0, 0, 0, 0, 0, 0, 0, 0)
$crcInput = $header + $action
$crc = Get-Fletcher16 $crcInput $crcInput.Length
$crcLow = [byte]($crc -band 0xFF)
$crcHigh = [byte](($crc -shr 8) -band 0xFF)
$request = $crcInput + [byte[]]($crcLow, $crcHigh, 0xAA, 0x56)

$requestPath = Join-Path $OutputDir "com17_current_config_request.bin"
$responsePath = Join-Path $OutputDir "com17_current_config_response.bin"
$framePath = Join-Path $OutputDir "com17_current_config_frame.bin"
$summaryPath = Join-Path $OutputDir "com17_current_config_summary.json"

[IO.File]::WriteAllBytes($requestPath, $request)

$serial = [System.IO.Ports.SerialPort]::new($Port, $BaudRate, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$serial.ReadTimeout = 50
$serial.WriteTimeout = 500
$serial.DtrEnable = $false
$serial.RtsEnable = $false

$memory = [System.IO.MemoryStream]::new()
$serialError = $null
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
catch {
    $serialError = $_.Exception.Message
}
finally {
    if ($serial.IsOpen) {
        $serial.Close()
    }
    $serial.Dispose()
}

$response = $memory.ToArray()
[IO.File]::WriteAllBytes($responsePath, $response)

$match = Find-CurrentConfigFrame $response
$result = [ordered]@{
    port = $Port
    baudRate = $BaudRate
    pedalTag = $PedalTag
    requestLength = $request.Length
    requestHex = ($request | ForEach-Object { $_.ToString("X2") }) -join " "
    responseLength = $response.Length
    serialError = $serialError
    matchedCurrentConfig = $false
    files = [ordered]@{
        request = (Resolve-Path $requestPath).Path
        response = (Resolve-Path $responsePath).Path
    }
}

if ($null -ne $match) {
    [IO.File]::WriteAllBytes($framePath, [byte[]]$match.frame)
    $result.matchedCurrentConfig = $true
    $result.frameOffset = $match.offset
    $result.frameLength = $match.frameLength
    $result.checksum = $match.checksum
    $result.summary = Get-CurrentConfigSummary ([byte[]]$match.frame)
    $result.files.frame = (Resolve-Path $framePath).Path
}

$result | ConvertTo-Json -Depth 8 | Set-Content -Path $summaryPath -Encoding UTF8
Get-Content -Path $summaryPath
