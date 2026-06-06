# ESP32-S3 V5 Pedal Recovery and SimHub Plugin Notes

This document records the recovery work performed on an ESP32-S3 based DIY FFB pedal using a V5 control board. It is intended as a reproducible troubleshooting log and a practical runbook for future recovery work.

## Final state

- Board family: ESP32-S3.
- Control board target: `ControlBoard_V5`, `PCB_VERSION=12`.
- Firmware family used successfully: development build for V5, not the older stable release.
- Protocol/config version: `DAP_VERSION_CONFIG_U8 = 172`.
- SimHub plugin version in source: `26.19.06`.
- Normal runtime serial port observed: `COM9` at `3000000` baud.
- Pedal assignment persisted: brake pedal, `pedalType=1`.
- Reverse servo direction persisted: `invertMotorDirection=1`.
- Current plugin installed in SimHub: `C:\Program Files (x86)\SimHub\DiyFfbPedal.dll`.
- MCP4725 analog output test firmware: `ControlBoard_V5_MCP4725_analogout`.
- MCP4725 runtime result: initialized successfully on `SDA=11`, `SCL=12`, address `0x60`.

## Key conclusion

For PCB V5, the correct firmware path is the V5 development firmware. The wiki's firmware table states that V5 does not currently have a stable release and should use a dev build. Attempts around the older stable commit did not produce the expected self-test/homing behavior on this board, while the current V5 development build did.

The SimHub side also needed to match the firmware protocol. The older/incorrect plugin DLL caused connection and protocol problems. Installing and then patching the current `DiyFfbPedal.dll` plugin resolved the major SimHub communication issue.

## Firmware selection and upload

The board was treated as an ESP32-S3 V5 control board. The relevant PlatformIO configuration is under `ESP32`:

```text
ESP32/platformio.ini
ESP32/platformio.envs/env.ControlBoard_V5.ini
```

Important configuration details:

```text
[env:ControlBoard_V5]
board = esp32-s3-devkitc-1
upload_protocol = esptool
PCB_VERSION=12
ENABLE_ESP_NOW
```

The working build was based on the latest development source at the time of recovery. The protocol version in both firmware and plugin was `172`, and the plugin reported firmware/plugin version `26.19.06`.

Recommended build/upload command from the firmware directory:

```powershell
cd D:\Projects\DIY-Sim-Racing-FFB-Pedal\ESP32
pio run -e ControlBoard_V5
pio run -e ControlBoard_V5 -t upload
```

If PlatformIO cannot automatically enter upload mode, manually place the ESP32-S3 into download mode:

1. Hold `BOOT`.
2. Tap or press `RESET`.
3. Release `RESET`.
4. Release `BOOT`.
5. Start upload.

To exit download mode after flashing, press `RESET` once or power-cycle the board.

When flashing manually with separate binary images, use the ESP32-S3 layout from the wiki:

```text
0x0000   bootloader.bin
0x8000   partitions.bin
0xe000   boot_app0.bin
0x10000  firmware.bin
```

In this recovery, a successful firmware flash was confirmed by the pedal entering homing/self-test after power-up.

## MCP4725 analog output validation

An additional V5 firmware environment was added for MCP4725-based analog output:

```text
ESP32/platformio.envs/env.ControlBoard_V5_MCP4725_analogout.ini
```

Important configuration details:

```text
[env:ControlBoard_V5_MCP4725_analogout]
PCB_VERSION=12
ENABLE_MCP4725_ANALOG_OUT_S3
ANALOG_OUT_MCP4725_SDA_PIN_U8=11
ANALOG_OUT_MCP4725_SCL_PIN_U8=12
ANALOG_OUT_MCP4725_I2C_ADDRESS_U8=0x60
ANALOG_OUT_MCP4725_I2C_CLOCK_U32=400000U
ANALOG_OUT_MCP4725_MAX_OUTPUT_FL32=0.90f
```

The firmware initializes MCP4725 after the USB/serial manager is ready. The runtime output maps the 16-bit joystick value to the MCP4725 12-bit DAC range and limits the output to `90%` of the MCP4725 supply voltage. Therefore, expected maximum analog output is approximately:

```text
VOUT_MAX ~= MCP4725_VCC * 0.90
```

Build command:

```powershell
cd D:\Projects\DIY-Sim-Racing-FFB-Pedal\ESP32
pio run -e ControlBoard_V5_MCP4725_analogout
```

During validation on 2026-06-06, PlatformIO upload through the CH343 runtime port timed out after the board switched into the ESP32-S3 native USB Serial/JTAG bootloader port. The firmware was then flashed successfully with the already-built factory image:

```powershell
$env:PYTHONIOENCODING='utf-8'
python -m esptool --chip esp32s3 --port COM18 --baud 460800 write-flash -z 0x0 .pio\build\ControlBoard_V5_MCP4725_analogout\firmware.factory.bin
```

The flash write completed and verified successfully. After reset, the runtime log on `COM9` at `3000000` baud confirmed MCP4725 initialization:

```text
MCP4725 analog output initialized on SDA=11 SCL=12
```

Hardware output was then checked externally and was reported successful. The recommended field validation remains:

1. Measure MCP4725 `VOUT` against `GND` before connecting any downstream analog input.
2. Confirm output starts near `0V`.
3. Confirm output rises smoothly with pedal input.
4. Confirm full-scale output stays near `MCP4725_VCC * 0.90`.
5. Confirm the downstream device's analog input voltage limit is not exceeded.

## Serial diagnosis

After firmware upload, the runtime serial port appeared as `COM9` using a CH343 USB-UART path. The serial protocol was verified directly at `3000000` baud, independently of SimHub.

Useful protocol facts:

```text
SOF: AA 55
EOF: AA 56
Config packet type: 100
Action packet type: 110
Basic state packet type: 120
Config packet length: 131 bytes
Action packet length: 24 bytes
Checksum: Fletcher-style checksum over header + payload, little-endian in footer
```

The direct test sent a valid `returnPedalConfig` action packet and received:

- `Type 100` config frames.
- `Type 120` state frames.
- ASCII logs such as `Return pedal config`.

This proved that the firmware serial protocol and physical link were functioning before further SimHub work.

## Pedal assignment recovery

The pedal initially appeared as `FFB_Pedal_NOASSIGNMENT`. Direct config reads showed:

```text
payloadType=100
version=172
pedalTag=1
pedalType=4
crcValid=true
```

`pedalType=4` maps to `PEDAL_ID_UNKNOWN`. The pedal was confirmed to be a brake pedal, so the config was changed to:

```text
pedalType=1
pedalTag=1
storeToEeprom=1
```

The config packet was rebuilt from the current device config, changing only the assignment fields and recalculating CRC. The firmware accepted it and logged:

```text
Updating pedal config from serial
Saving into EEPROM
Successfully stored config in EPROM
```

After cleanup, a final readback showed:

```text
pedalType=1
pedalTag=1
storeToEeprom=0
crcValid=true
```

Backup artifacts from this operation are archived locally and intentionally not committed:

```text
_local_archive/hardware_backup/20260604_234619_assign_brake_com9
```

Important note: USB HID product naming is initialized during boot. After changing `pedalType`, the board must be reset or power-cycled before Windows/SimHub changes from `FFB_Pedal_NOASSIGNMENT` to the assigned pedal identity.

## SimHub plugin replacement

The installed SimHub plugin was initially stale/incorrect. The old plugin identity showed in logs as:

```text
User.PluginSdkDemo.DIY_FFB_Pedal
Starting DIY active pedal plugin
```

The current plugin should load as:

```text
DiyFfbPedal.DIY_FFB_Pedal
Starting DIY FFB pedal plugin
```

The current plugin DLL was built from:

```text
SimHubPlugin/DiyFfbPedal.sln
```

Build prerequisites:

- Visual Studio Build Tools MSBuild.
- .NET Framework 4.8 Developer Pack / Targeting Pack.

Build command:

```powershell
cd D:\Projects\DIY-Sim-Racing-FFB-Pedal\SimHubPlugin
& 'C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\MSBuild\Current\Bin\MSBuild.exe' .\DiyFfbPedal.sln /p:Configuration=Release /p:Platform='Any CPU' /p:OutputPath=bin\Release\ /v:minimal
```

The build produced:

```text
SimHubPlugin/bin/Release/DiyFfbPedal.dll
```

SimHub must be closed before replacing the installed plugin:

```powershell
Copy-Item D:\Projects\DIY-Sim-Racing-FFB-Pedal\SimHubPlugin\bin\Release\DiyFfbPedal.dll 'C:\Program Files (x86)\SimHub\DiyFfbPedal.dll' -Force
```

Backups created during this work included:

```text
C:\Program Files (x86)\SimHub\DiyFfbPedal.dll.bak_20260605_213058
C:\Program Files (x86)\SimHub\DiyFfbPedal.dll.bak_20260605_221456
```

## Fixing `Invalid packet detected (Type: 110). Skipping SOF.`

This log is emitted by the firmware when a `Type=110` action packet has a recognized type and apparent length but fails validation, typically CRC or version validation.

It should not be ignored if it repeats continuously. A single transient line during reconnect may be harmless, but repeated lines mean the firmware is rejecting SimHub action/effect packets. That can break ABS, RPM effects, wheel slip, G-force, road impact, custom vibration, assignment commands, or config requests.

Directly generated `Type=110` packets were accepted by the firmware without this error, so the issue was isolated to the SimHub plugin's action send path.

The plugin was patched in:

```text
SimHubPlugin/PluginCallback/PedalIoCallback.cs
SimHubPlugin/DIYFFBPedal.cs
SimHubPlugin/UICallback/btnCallbacks.cs
SimHubPlugin/PluginCallback/PluginMiscHelper.cs
```

Key changes:

- `DAP_action_st` packets are now built as deterministic 24-byte arrays rather than relying on unsafe struct pointer layout and marshaling.
- The checksum is computed over exactly 20 bytes: header + action payload.
- Serial writes are protected with locks.
- High-frequency action sends no longer discard the input buffer before every write.
- Local `DAP_action_st` variables are explicitly initialized with `default`.

This made the plugin's action packets match the firmware protocol:

```text
header  = 6 bytes
payload = 14 bytes
footer  = 4 bytes
total   = 24 bytes
```

## Reverse servo direction persistence

The UI option `Reverse Servo Direction` maps to:

```text
payloadPedalConfig.invertMotorDirection_u8
```

The firmware reads this value during startup:

```text
bool invMotorDir = dap_config_st_local.payloadPedalConfig_st.invertMotorDirection_u8 > 0;
stepper = new StepperWithLimits(..., invMotorDir, ...);
```

Therefore, changing this option while the pedal is already running updates the runtime config, but it does not reconstruct the stepper/servo direction objects. The direction change requires a pedal reset or power-cycle to take effect.

The original SimHub UI path sent most live changes through `SendConfigWithoutSaveToEEPROM`, so the checkbox could update RAM but would not persist after reboot. Direct readback confirmed:

```text
invertMotorDirection=1
storeToEeprom=0
```

The value was written directly to EEPROM by sending the current config with:

```text
invertMotorDirection=1
storeToEeprom=1
```

The firmware confirmed:

```text
Saving into EEPROM
Successfully stored config in EPROM
```

Final readback:

```text
invertMotorDirection=1
storeToEeprom=0
crcValid=true
```

Backup artifacts from this operation are archived locally and intentionally not committed:

```text
_local_archive/hardware_backup/20260605_221331_persist_reverse_servo_com9
```

The SimHub plugin was then patched in:

```text
SimHubPlugin/UIFunction/GeneralSetting_PedalSetting.xaml.cs
SimHubPlugin/PluginCallback/ConfigBufferQueueHelper.cs
```

Key changes:

- Toggling `Reverse Servo Direction` sets `payloadHeader_.storeToEeprom = 1`.
- The config queue now checks `storeToEeprom`.
- If `storeToEeprom=1`, the queue sends through `SendConfig`.
- Otherwise, normal live preview still uses `SendConfigWithoutSaveToEEPROM`.

This avoids unnecessary Flash writes for normal live tuning while making the startup-only direction parameter persistent.

## Current operational checklist

For a recovered V5 ESP32-S3 brake pedal:

1. Flash `ControlBoard_V5` development firmware, not an older stable package.
2. Confirm self-test/homing after reset.
3. Confirm runtime serial port at `3000000` baud.
4. Read config and verify `version=172`.
5. Verify `pedalType=1` for brake.
6. Verify `storeToEeprom=0` after any saved write has completed.
7. Install the matching `DiyFfbPedal.dll` plugin into SimHub.
8. Restart SimHub after plugin replacement.
9. Reset or power-cycle the pedal after changing assignment or reverse servo direction.
10. For analog-output testing, flash `ControlBoard_V5_MCP4725_analogout` and verify MCP4725 startup logs plus `VOUT` range before connecting external equipment.

## Safety notes

- Homing/self-test moves the pedal. Keep the mechanism clear before reset or power-up.
- Reversing servo direction can significantly change homing behavior. After changing it, be ready to remove power if the pedal moves unexpectedly.
- Do not repeatedly save live-tuning changes to EEPROM. Use EEPROM writes only for parameters that must survive reboot, such as assignment and reverse servo direction.
- If MCP4725 is powered from `5V`, verify the I2C pull-ups do not pull ESP32-S3 `SDA/SCL` above safe logic levels. Use 3.3V pull-ups or level shifting if required.

## Useful recovery indicators

Healthy firmware startup includes lines similar to:

```text
Start homing
Move to min
Min endstop reached.
Max endstop reached
Setup end
```

A successful config save includes:

```text
Updating pedal config from serial
Config update received: config handling task
Update config: pedal update task
Updating the calc params
Saving into EEPROM
Successfully stored config in EPROM
```

Repeated `Invalid packet detected (Type: 110). Skipping SOF.` indicates plugin-to-firmware action packet validation problems and should be investigated rather than ignored.
