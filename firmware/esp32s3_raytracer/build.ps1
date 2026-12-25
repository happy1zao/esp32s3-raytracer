# build.ps1 - ESP32-S3 光追固件 并行编译 + 可选烧录（本地离线 arduino-cli）
#
# 编译加速 / 性能优化策略：
#   1. -j 0 按 CPU 核数并行编译（arduino-cli --jobs）；
#   2. 覆盖优化等级为 -O2（计算热路径优先速度，覆盖平台默认 -Os）；
#   3. 板卡选项：240MHz、No OTA 分区（释放应用空间、裁剪 OTA 冗余）、4MB Flash；
#   4. 构建目录独立缓存，二次编译增量复用；
#   5. 固件侧热路径 IRAM_ATTR / always_inline、静态帧缓冲零拷贝（见 .ino 与头文件）。
#
# 用法：
#   .\build.ps1                # 仅编译
#   .\build.ps1 -Upload        # 编译并烧录
#   .\build.ps1 -Port <PORT>  # 指定串口
param(
    [string]$Sketch = "",
    [string]$Fqbn   = "esp32:esp32:esp32s3",
    [string]$Port   = "auto",
    [switch]$Upload,
    [int]   $Jobs   = 0
)

# 默认草图目录：本脚本所在目录（.ino 与脚本同目录，可移植，不含本机绝对路径）
if (-not $Sketch) { $Sketch = $PSScriptRoot }

# arduino-cli：本机部署在 C:\ESP32\tools（ASCII 路径）。中文用户名路径下 Xtensa
# 链接器读不到中文目录里的预编译库，故数据目录(Arduino15)与构建目录都必须在纯 ASCII。
$cli = "C:\ESP32\tools\arduino-cli.exe"
if (-not (Test-Path $cli)) { $cli = "arduino-cli" }

# Arduino15 数据目录（packages/index）已迁到 ASCII；--config-dir 同时作为数据目录。
$cliDataDir = "C:\ESP32\Arduino15"

$name  = Split-Path $Sketch -Leaf
# 构建目录固定 ASCII（旧机在 sketch 目录下，中文用户名路径会导致 .o/.a 读写失败）
$build = "C:\ESP32\build\$name"

# 板卡选项：240MHz、No OTA、4MB Flash、QSPI PSRAM；Serial=UART0（GPIO43/44，对应板载 COM 口，烧录+通信同路）
# 原生 USB 口（GPIO19/20）留作后续 TinyUSB CDC 扩展。
$boardOpts = "CPUFreq=240,PartitionScheme=no_ota,FlashSize=4M,PSRAM=enabled,JTAGAdapter=builtin,USBMode=hwcdc,CDCOnBoot=default"

# 编译属性覆盖：-O2 释放优化（实测 -O3 在 Xtensa 无 SIMD 下不增收益且代码增大，故保留 -O2）；
# fast-math 允许浮点结合律重排/省 errno；关闭调试日志级别以省代码/时间
$buildProps = @(
    "compiler.optimization_flags=-O2 -ffast-math -fno-math-errno",
    "compiler.optimization_flags.release=-O2 -ffast-math -fno-math-errno",
    "build.code_debug=0"
)

$propArgs = $buildProps | ForEach-Object { "--build-property", $_ }

Write-Host "[build] sketch=$Sketch"
Write-Host "[build] fqbn=$Fqbn opts=$boardOpts"
Write-Host "[build] cache=$build"

& $cli --config-dir $cliDataDir compile `
    --fqbn $Fqbn `
    --board-options $boardOpts `
    --build-path $build `
    --jobs $Jobs `
    --warnings default `
    @propArgs `
    $Sketch

if ($LASTEXITCODE -ne 0) { throw "compile failed (exit $LASTEXITCODE)" }

$bin = Join-Path $build "$name.ino.bin"
if (Test-Path $bin) {
    $kb = [math]::Round((Get-Item $bin).Length / 1KB)
    Write-Host "[build] ok -> $bin ($kb KB)"
}

if ($Upload) {
    if ($Port -eq "auto") {
        $list = & $cli board list 2>$null | Out-String
        $m = [regex]::Match($list, '(COM\d+)')
        if (-not $m.Success) { throw "no serial port found - is the board plugged in?" }
        $Port = $m.Groups[1].Value
    }
    Write-Host "[upload] port=$Port"
    & $cli --config-dir $cliDataDir upload -p $Port --fqbn $Fqbn --input-dir $build $Sketch
    if ($LASTEXITCODE -ne 0) { throw "upload failed (exit $LASTEXITCODE)" }
    Write-Host "[upload] done"
}
