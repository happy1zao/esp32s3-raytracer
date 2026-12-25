# build.ps1 - RP2350 (Pico2) worker 固件构建（Pico SDK C / M33 硬浮点）
#
# 前置（本机 ASCII 路径口径，与 S3 侧一致）：
#   - pico-sdk 2.3.1 源码在 C:\ESP32\pico-sdk（PICO_SDK_PATH）
#   - arm-none-eabi-gcc 在 C:\ESP32\rp2350-toolchain\...\bin
#   - cmake/ninja 在 C:\ESP32\tools
#   - 构建目录固定 ASCII：C:\ESP32\build\pico2_worker_w<id>
#
# 用法：
#   .\build.ps1 -WorkerId 0   # 编槽位 0
#   .\build.ps1 -WorkerId 1   # 编槽位 1
#   .\build.ps1 -WorkerId 0 -Clean
#
# 产物：对应 build 目录下 pico2_worker.elf/.bin/.hex（无 UF2，picotool 直烧 elf）。
param(
    [int]$WorkerId = 0,
    [switch]$Clean
)

$ErrorActionPreference = "Stop"

$sdk   = "C:\ESP32\pico-sdk"
$arm   = "C:\ESP32\rp2350-toolchain\xpack-arm-none-eabi-gcc-15.2.1-1.1\bin"
$env:PICO_SDK_PATH = $sdk
$env:Path = "C:\ESP32\tools\cmake\bin;C:\ESP32\tools\bin;$arm;$env:Path"

$proj = $PSScriptRoot
$name = "pico2_worker_w$WorkerId"
$build = "C:\ESP32\build\$name"

if ($Clean -and (Test-Path $build)) { Remove-Item $build -Recurse -Force }
New-Item -ItemType Directory -Force -Path $build | Out-Null

Write-Host "[pico2] worker_id=$WorkerId proj=$proj build=$build"

cmake -G Ninja -B $build -S $proj -DCMAKE_BUILD_TYPE=Release -DPICO_WORKER_ID=$WorkerId
if ($LASTEXITCODE -ne 0) { throw "cmake configure failed ($LASTEXITCODE)" }

cmake --build $build
if ($LASTEXITCODE -ne 0) { throw "build failed ($LASTEXITCODE)" }

$elf = Join-Path $build "pico2_worker.elf"
if (Test-Path $elf) {
    $kb = [math]::Round((Get-Item $elf).Length / 1KB)
    Write-Host "[pico2] ok -> $elf ($kb KB)"
}
