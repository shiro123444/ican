# 关闭 8088 端口转发（中继 + ssh 转发都清掉）
param([int]$Port = 8088)

$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$pidFile = Join-Path $here "forward_8088.pid"

# 1) 中继进程（记在本文件的 PID）
if (Test-Path $pidFile) {
    $old = (Get-Content $pidFile -ErrorAction SilentlyContinue | Select-Object -First 1)
    if ($old -and $old -match '^\d+$') {
        Stop-Process -Id ([int]$old) -Force -ErrorAction SilentlyContinue
    }
    Remove-Item $pidFile -Force -ErrorAction SilentlyContinue
}

# 2) 任何还占着这个端口的进程（plink / python 中继 / 上一轮残留）
for ($i = 0; $i -lt 10; $i++) {
    $own = Get-NetTCPConnection -LocalPort $Port -State Listen -ErrorAction SilentlyContinue |
        Select-Object -ExpandProperty OwningProcess -Unique
    if (-not $own) { break }
    foreach ($op in $own) {
        $p = Get-Process -Id $op -ErrorAction SilentlyContinue
        if ($p -and $p.ProcessName -in @("plink", "python", "python3", "pythonw")) {
            Stop-Process -Id $op -Force -ErrorAction SilentlyContinue
        }
    }
    Start-Sleep -Milliseconds 400
}

$still = Get-NetTCPConnection -LocalPort $Port -State Listen -ErrorAction SilentlyContinue
if ($still) {
    $pids = ($still.OwningProcess | Sort-Object -Unique) -join ","
    $names = ($still.OwningProcess | Sort-Object -Unique | ForEach-Object {
        (Get-Process -Id $_ -ErrorAction SilentlyContinue).ProcessName }) -join ","
    Write-Host "8088 仍被占用：PID $pids ($names)，请手动处理"
    exit 1
}
Write-Host "8088 已释放"
