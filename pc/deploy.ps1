# pc/deploy.ps1 —— 把 car/ 下所有文件部署到车端 ~/racecar/
#   顶层文件保持扁平；term_assets/ 会单独建目录后复制（xterm 静态资源）
#
#   pc\deploy.ps1                只列要传的文件（不传）
#   pc\deploy.ps1 -Go            真传
#   pc\deploy.ps1 -Go -Check     传完在车上跑一遍 deploy_check.sh
#   pc\deploy.ps1 -Go -Only racecar_web.py,racecar_ui.html   只传指定文件（改前端的常用姿势）
#
# 连接信息读 map_anno\car.json（与标注工具共用一份）；字段见 car.example.json。
param(
    [switch]$Go,
    [switch]$Check,
    [string[]]$Only,
    [string]$CarJson = (Join-Path (Split-Path -Parent $PSScriptRoot) "map_anno\car.json")
)

$ErrorActionPreference = "Stop"
if ($Only) {
    # 兼容 -Only a.py,b.html 和 powershell -File 把数组当成一个字符串的情况
    $Only = @($Only | ForEach-Object { $_ -split ',' } | Where-Object { $_ })
}
$here = $PSScriptRoot
$root = Split-Path -Parent $here
$src = Join-Path $root "car"
$target_dir = "/home/bianbu/racecar/"

if (-not (Test-Path $src)) { throw "找不到目录: $src" }
if (-not (Test-Path $CarJson)) {
    Write-Host "找不到 $CarJson"
    Write-Host "第一次用：Copy-Item map_anno\car.example.json map_anno\car.json，改 plink/pscp 两行，再跑 python map_anno\car_doctor.py"
    exit 1
}

$cfg = Get-Content $CarJson -Raw | ConvertFrom-Json
foreach ($k in @("host", "user", "password")) {
    if (-not $cfg.$k) { throw "car.json 缺少 $k（跑 map_anno\car_doctor.py 看看）" }
}
$ws = if ($cfg.remote_ws) { $cfg.remote_ws } else { "/home/bianbu/racecar" }
$target_dir = "$ws/"
$port = if ($cfg.port) { [int]$cfg.port } else { 22 }

function Resolve-Bin($value, $name) {
    if ($value -and (Test-Path $value)) { return $value }
    $cmd = Get-Command $name -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    return $null
}
$pscp = Resolve-Bin $cfg.pscp "pscp"
$plink = Resolve-Bin $cfg.plink "plink"
if (-not $pscp) { throw "找不到 pscp：装 PuTTY 或改 car.json 里的 pscp 路径" }
if ($Check -and -not $plink) { throw "找不到 plink（-Check 需要）：装 PuTTY 或改 car.json 里的 plink 路径" }

# 收集要传的文件（car/ 顶层保持扁平；term_assets/ 是唯一的静态资源子目录）
$files = Get-ChildItem $src -File | Sort-Object Name
if ($Only) {
    $missing = $Only | Where-Object { -not (Test-Path (Join-Path $src $_)) }
    if ($missing) { throw "car/ 下没有这些文件: $($missing -join ', ')" }
    $files = $files | Where-Object { $Only -contains $_.Name }
}
$assetDir = Join-Path $src "term_assets"
$assetFiles = @()
if (-not $Only -and (Test-Path $assetDir)) {
    $assetFiles = Get-ChildItem $assetDir -File | Sort-Object Name
}
# presets/：只传“出厂自带”的文件；index.json / state.json / backups 是车端运行时数据，绝不覆盖
$presetDir = Join-Path $src "presets"
$presetFiles = @()
if (-not $Only -and (Test-Path $presetDir)) {
    $presetFiles = Get-ChildItem $presetDir -File |
        Where-Object { $_.Name -notin @("index.json", "state.json") } |
        Sort-Object Name
}
if (-not $files -and -not $assetFiles -and -not $presetFiles) { throw "没有文件可传" }

$totalKB = [math]::Round(((@($files) + @($assetFiles) + @($presetFiles)) |
    Measure-Object Length -Sum).Sum / 1KB, 1)
Write-Host "目标: $($cfg.user)@$($cfg.host):$port $target_dir"
Write-Host "文件: $($files.Count) 个 + term_assets $($assetFiles.Count) 个 + presets $($presetFiles.Count) 个，共 $totalKB KB"
foreach ($f in $files) { Write-Host ("  {0,-34} {1,9:N1} KB" -f $f.Name, ($f.Length / 1KB)) }
foreach ($f in $assetFiles) { Write-Host ("  term_assets/{0,-22} {1,9:N1} KB" -f $f.Name, ($f.Length / 1KB)) }
foreach ($f in $presetFiles) { Write-Host ("  presets/{0,-26} {1,9:N1} KB" -f $f.Name, ($f.Length / 1KB)) }

if (-not $Go) {
    Write-Host ""
    Write-Host "只是预览。确认后加 -Go 真传："
    Write-Host "  pc\deploy.ps1 -Go"
    exit 0
}

$pscpArgs = @("-batch", "-P", "$port", "-pw", $cfg.password)
if ($cfg.hostkey) { $pscpArgs += @("-hostkey", $cfg.hostkey) }
$pscpArgs += @(($files | ForEach-Object { $_.FullName }))
$pscpArgs += @("$($cfg.user)@$($cfg.host):$target_dir")

Write-Host ""
Write-Host "开始传输..."
if ($files) {
    & $pscp @pscpArgs
    if ($LASTEXITCODE -ne 0) { throw "pscp 失败（退出码 $LASTEXITCODE）" }
}
if ($assetFiles) {
    if (-not $plink) { throw "要传 term_assets，但找不到 plink（需要在车上建目录）" }
    $sshArgs = @("-ssh", "-batch", "-P", "$port", "-pw", $cfg.password)
    if ($cfg.hostkey) { $sshArgs += @("-hostkey", $cfg.hostkey) }
    $sshArgs += @("$($cfg.user)@$($cfg.host)", "mkdir -p '$ws/term_assets'")
    & $plink @sshArgs
    if ($LASTEXITCODE -ne 0) { throw "远程建 term_assets 目录失败" }
    $assetArgs = @("-batch", "-P", "$port", "-pw", $cfg.password)
    if ($cfg.hostkey) { $assetArgs += @("-hostkey", $cfg.hostkey) }
    $assetArgs += @(($assetFiles | ForEach-Object { $_.FullName }))
    $assetArgs += @("$($cfg.user)@$($cfg.host):$ws/term_assets/")
    & $pscp @assetArgs
    if ($LASTEXITCODE -ne 0) { throw "term_assets 传输失败（退出码 $LASTEXITCODE）" }
}
if ($presetFiles) {
    if (-not $plink) { throw "要传 presets，但找不到 plink（需要在车上建目录）" }
    $sshArgs = @("-ssh", "-batch", "-P", "$port", "-pw", $cfg.password)
    if ($cfg.hostkey) { $sshArgs += @("-hostkey", $cfg.hostkey) }
    $sshArgs += @("$($cfg.user)@$($cfg.host)", "mkdir -p '$ws/presets'")
    & $plink @sshArgs
    if ($LASTEXITCODE -ne 0) { throw "远程建 presets 目录失败" }
    $presetArgs = @("-batch", "-P", "$port", "-pw", $cfg.password)
    if ($cfg.hostkey) { $presetArgs += @("-hostkey", $cfg.hostkey) }
    $presetArgs += @(($presetFiles | ForEach-Object { $_.FullName }))
    $presetArgs += @("$($cfg.user)@$($cfg.host):$ws/presets/")
    & $pscp @presetArgs
    if ($LASTEXITCODE -ne 0) { throw "presets 传输失败（退出码 $LASTEXITCODE）" }
}
Write-Host "传输完成 ✅"

if ($Check) {
    Write-Host ""
    Write-Host "跑车上自检 deploy_check.sh ..."
    $sshArgs = @("-ssh", "-batch", "-P", "$port", "-pw", $cfg.password)
    if ($cfg.hostkey) { $sshArgs += @("-hostkey", $cfg.hostkey) }
    $sshArgs += @("$($cfg.user)@$($cfg.host)", "cd $ws && bash deploy_check.sh")
    & $plink @sshArgs
}
