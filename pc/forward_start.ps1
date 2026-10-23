# 本机 -> 小车 8088 端口转发（默认绑 0.0.0.0，局域网可直接访问）
#
#   powershell -ExecutionPolicy Bypass -File pc\forward_start.ps1
#   powershell -ExecutionPolicy Bypass -File pc\forward_start.ps1 -CarIp 10.42.0.241 -Port 8088
#   powershell -ExecutionPolicy Bypass -File pc\forward_start.ps1 -Mode ssh      # 仅 127.0.0.1 用
#
# 两种模式：
#   relay（默认）PC 上的 TCP 中继 lan_relay.py：车端看到的来源是 PC 的真实 IP，
#                局域网浏览器功能完整（能开车、能点「允许远程动作」「安全锁」）
#   ssh           plink -L 本地转发：车端看到的来源是 127.0.0.1，会被 REMOTE_LOCK
#                拦掉动作类接口，只适合"看"，不适合遥控
param(
    [string]$CarIp = "10.42.0.241",
    [int]$Port = 8088,
    [ValidateSet("relay", "ssh")][string]$Mode = "relay",
    [string]$ListenAddress = "0.0.0.0"
)

$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$root = Split-Path -Parent $here

# 连接信息优先从 map_anno/car.json 读（与标注工具共用一份配置）
$cfg = $null
$carJson = Join-Path $root "map_anno\car.json"
if (Test-Path $carJson) {
    try { $cfg = Get-Content $carJson -Raw | ConvertFrom-Json } catch { Write-Host "car.json 解析失败: $_" }
}
if (-not $PSBoundParameters.ContainsKey("CarIp") -and $cfg -and $cfg.host) { $CarIp = $cfg.host }
$carUser = if ($cfg -and $cfg.user) { $cfg.user } else { "bianbu" }
$carPw = if ($cfg -and $cfg.password) { $cfg.password } else { "bianbu" }
$carKey = if ($cfg -and $cfg.hostkey) { $cfg.hostkey } else { "" }

# python：PATH 里的 python / py
$python = (Get-Command python -ErrorAction SilentlyContinue).Source
if (-not $python) { $python = (Get-Command py -ErrorAction SilentlyContinue).Source }
if (-not $python) {
    Write-Host "找不到 python，请装 Python 3 并加入 PATH"
    exit 1
}

# 先清掉旧实例，避免端口占用（等端口真正释放）
& (Join-Path $here "forward_stop.ps1") -Port $Port | Out-Null
for ($i = 0; $i -lt 20; $i++) {
    if (-not (Get-NetTCPConnection -LocalPort $Port -State Listen -ErrorAction SilentlyContinue)) { break }
    Start-Sleep -Milliseconds 300
}
if (Get-NetTCPConnection -LocalPort $Port -State Listen -ErrorAction SilentlyContinue) {
    Write-Host "端口 $Port 被其他程序占用，先关掉它再试"
    exit 1
}

if ($Mode -eq "relay") {
    $out = Join-Path $here "forward_8088.log"
    $err = Join-Path $here "forward_8088.err.log"
    $proc = Start-Process -FilePath $python -PassThru -WindowStyle Hidden `
        -ArgumentList @((Join-Path $here "lan_relay.py"),
                        "--listen", $ListenAddress, "--port", "$Port",
                        "--target", "${CarIp}:${Port}") `
        -RedirectStandardOutput $out -RedirectStandardError $err
    $pidFile = Join-Path $here "forward_8088.pid"
    Set-Content -Path $pidFile -Value $proc.Id
} else {
    # plink：car.json → PATH → PuTTY 默认安装位置
    $plink = if ($cfg -and $cfg.plink) { $cfg.plink } else { $null }
    if (-not $plink -or -not (Test-Path $plink)) {
        $plink = (Get-Command plink -ErrorAction SilentlyContinue).Source
    }
    if (-not $plink) { $plink = "C:\Program Files\PuTTY\plink.exe" }
    if (-not (Test-Path $plink)) {
        Write-Host "找不到 plink：装 PuTTY，或在 map_anno\car.json 里写好 plink 路径"
        exit 1
    }
    $out = Join-Path $here "forward_8088.log"
    $err = Join-Path $here "forward_8088.err.log"
    $argList = @("-ssh", "-batch", "-pw", $carPw)
    if ($carKey) { $argList += @("-hostkey", $carKey) }
    $argList += @("-L", "${ListenAddress}:${Port}:127.0.0.1:${Port}", "-N", "$carUser@$CarIp")
    Start-Process -FilePath $plink -WindowStyle Hidden `
        -ArgumentList $argList `
        -RedirectStandardOutput $out -RedirectStandardError $err
}

Start-Sleep -Seconds 3

$listen = Get-NetTCPConnection -LocalPort $Port -State Listen -ErrorAction SilentlyContinue |
    Select-Object -ExpandProperty LocalAddress -Unique
if (-not $listen) {
    Write-Host "启动失败，日志: $err"
    Get-Content $err -ErrorAction SilentlyContinue | Select-Object -Last 10
    exit 1
}

$code = "?"
try { $code = (Invoke-WebRequest "http://127.0.0.1:$Port/api/status" -UseBasicParsing -TimeoutSec 8).StatusCode }
catch { $code = "ERR" }

$lanIps = Get-NetIPAddress -AddressFamily IPv4 |
    Where-Object { $_.IPAddress -notmatch '^(127\.|169\.254\.)' } |
    Select-Object -ExpandProperty IPAddress

Write-Host "OK  [$Mode]  监听 $($listen -join ', '):$Port  ->  ${CarIp}:${Port}  自检 HTTP $code"
if ($code -ne 200) { exit 1 }
foreach ($ip in $lanIps) { Write-Host "    局域网访问:  http://${ip}:$Port" }
Write-Host "  日志: $out"
Write-Host "  停止: powershell -ExecutionPolicy Bypass -File `"$(Join-Path $here 'forward_stop.ps1')`""
