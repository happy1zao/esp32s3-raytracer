# flash.ps1 - 烧录 Pico2 (RP2350) worker 固件（picotool，直烧 .elf，无需 UF2）
#
# 前置：板子已进入 BOOTSEL 模式（枚举为 RP2350 Boot / 大容量存储盘）。
# 若板子跑的是我们自己的固件（无 MicroPython REPL），需物理进 BOOTSEL：
#   拔 USB -> 按住 BOOTSEL -> 插 USB -> 松开 BOOTSEL。
#
# 用法：
#   .\flash.ps1 -WorkerId 0                       # 单块 BOOTSEL 时直接烧
#   .\flash.ps1 -WorkerId 0 -Bus 2 -Address 10    # 多块 BOOTSEL 时按总线/地址选板
#   .\flash.ps1 -WorkerId 1 -NoReboot            # 烧完不复位（便于继续烧下一块）
#
# 选板参数来自 `picotool info` 输出的 bus / address；多块同时在线时必须指定，
# 否则 picotool 无法定位唯一设备。
param(
    [int]$WorkerId = 0,
    [int]$Bus = -1,
    [int]$Address = -1,
    [switch]$NoReboot
)

$ErrorActionPreference = "Stop"

$pt    = "C:\ESP32\tools\picotool\picotool\picotool.exe"
$build = "C:\ESP32\build\pico2_worker_w$WorkerId"
$elf   = Join-Path $build "pico2_worker.elf"

if (-not (Test-Path $elf)) { throw "elf not found: $elf (先跑 build.ps1 -WorkerId $WorkerId)" }

$args = @("load", $elf, "-v", "-f")
if (-not $NoReboot) { $args += "-x" }
if ($Bus -ge 0)      { $args += @("--bus", $Bus) }
if ($Address -ge 0)  { $args += @("--address", $Address) }

Write-Host "[flash] worker_id=$WorkerId elf=$elf"
& $pt @args
if ($LASTEXITCODE -ne 0) { throw "picotool load failed (exit $LASTEXITCODE)" }
Write-Host "[flash] worker $WorkerId rebooted into application"
