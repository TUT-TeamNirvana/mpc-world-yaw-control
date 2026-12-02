---
name: flash-boards
description: >-
  Build and flash upper (gimbal) or lower (chassis) STM32 boards via CMSIS-DAP
  with hard UID checks. Use when the user asks to 烧录, flash gimbal/chassis,
  上板, 下板, Vision gimbal, or DAP serial/UID for this dual-board robot.
---

# Flash upper / lower boards

Repo root: `mpc-world-yaw-control`. Toolchain OpenOCD under `D:/Codex/toolchains/stm32`.

## Board map (do not swap)

| Role | Meaning | DAP serial | MCU UID | CMake preset | Role define |
|------|---------|------------|---------|--------------|-------------|
| **下板 / 底盘** | chassis, big yaw DM4310 | `134244635068` | `00460028-4d31500a-20323235` | `Debug` | `CHASSIS` |
| **上板 / 云台** | gimbal, small yaw + pitch + vision | `7afc8f2e` | `00230025-34394706-33353131` | `Gimbal-Vision-Debug` (default) or `Gimbal-Debug` | `GIMBAL` |

- `openocd_dap.cfg` defaults to **chassis** serial only.
- Never flash without reading UID and matching the table.
- Shared headers (e.g. `gimbal_yaw_double.h` deadband) → flash **both** boards.

## Preferred method (direct OpenOCD)

`tools/debug_chain.ps1 -Action FlashChassis` does a full-chip backup dump that often fails on wireless DAP.  
`FlashGimbal` still loads `openocd_dap.cfg` (chassis serial) — **unsafe for 上板**.

Use this pattern instead (PowerShell, from repo root).

### Shared vars

```powershell
$pwsh = "C:\Program Files\PowerShell\7\pwsh.exe"
$root = (Resolve-Path .).Path
$tc = "D:/Codex/toolchains/stm32"
$ocd = "$tc/openocd/xpack-openocd-0.12.0-7/bin/openocd.exe"
$scripts = "$tc/openocd/xpack-openocd-0.12.0-7/openocd/scripts"
```

### Flash 下板 only (chassis)

```powershell
& $pwsh -NoProfile -ExecutionPolicy Bypass -File ".\tools\debug_chain.ps1" -Action Build -Preset Debug
$elfUnix = ("$root\build\Debug\StandardRobotpp_master.elf").Replace('\','/')
$cfg = "$root\build\flash-chassis.cfg"
@"
source [find interface/cmsis-dap.cfg]
cmsis-dap backend usb_bulk
transport select swd
adapter serial 134244635068
source [find target/stm32f4x.cfg]
adapter speed 1000
init
reset halt
set words [read_memory 0x1fff7a10 32 3]
set uid [format "%08x-%08x-%08x" [lindex `$words 0] [lindex `$words 1] [lindex `$words 2]]
echo "MCU_UID=`$uid"
if {![string equal -nocase `$uid {00460028-4d31500a-20323235}]} {error "MCU UID mismatch: expected chassis"}
flash erase_sector 0 0 last
program {$elfUnix} verify reset
shutdown
"@ | Set-Content -Encoding ascii $cfg
& $ocd -s $scripts -f $cfg
```

### Flash 上板 only (gimbal Vision)

```powershell
& $pwsh -NoProfile -ExecutionPolicy Bypass -File ".\tools\debug_chain.ps1" -Action Build -Preset Gimbal-Vision-Debug
$elfUnix = ("$root\build\Gimbal-Vision-Debug\StandardRobotpp_master.elf").Replace('\','/')
$cfg = "$root\build\flash-gimbal.cfg"
@"
source [find interface/cmsis-dap.cfg]
cmsis-dap backend usb_bulk
transport select swd
adapter serial 7afc8f2e
source [find target/stm32f4x.cfg]
adapter speed 1000
init
reset halt
set words [read_memory 0x1fff7a10 32 3]
set uid [format "%08x-%08x-%08x" [lindex `$words 0] [lindex `$words 1] [lindex `$words 2]]
echo "MCU_UID=`$uid"
if {![string equal -nocase `$uid {00230025-34394706-33353131}]} {error "MCU UID mismatch: expected gimbal"}
flash erase_sector 0 0 last
program {$elfUnix} verify reset
shutdown
"@ | Set-Content -Encoding ascii $cfg
& $ocd -s $scripts -f $cfg
```

For non-vision 上板, use preset `Gimbal-Debug` and ELF under `build\Gimbal-Debug\`.

### Flash both

1. 下板 first, then 上板 (or reverse if user specifies).  
2. Confirm both lines: `Verified OK` and correct `MCU_UID=`.

## Agent rules

1. Ask which board if unclear: 上板 / 下板 / 两边.  
2. Request hardware-write approval before programming.  
3. On SWD write fail, retry with `reset halt` + `flash erase_sector 0 0 last` (already in templates).  
4. Do not use `openocd_dap.cfg` alone for 上板.  
5. After flash, report board role, DAP serial, UID, preset, verify result.

## RTT note

RTT attach must use the **same DAP serial** as the board under test. Chassis RTT ≠ gimbal RTT.
