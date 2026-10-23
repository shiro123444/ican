#Requires -Version 5.1
<#
.SYNOPSIS
  准备 xquant 量化所需的标定数据集（从本车训练集里取图 + 生成 calib_list.txt）。

.DESCRIPTION
  1) 从训练集 images/train 里按文件名排序取前 N 张（默认全取）复制到 data/Calib/；
     红绿灯样本交错取，保证 red/green 均衡。
  2) 生成 data/calib_list.txt，每行一张图的【相对路径】（相对 xquant 工程根目录）。

.PARAMETER Source
  训练集图片目录。默认指向学习资料里的 yolov5 数据集。

.PARAMETER OutRoot
  xquant 工程根目录（默认脚本所在目录）。

.PARAMETER Limit
  最多取多少张。0 表示全部。

.EXAMPLE
  powershell -ExecutionPolicy Bypass -File .\prepare_calib.ps1 -Source '<训练集 images\train 路径>'
  powershell -ExecutionPolicy Bypass -File .\prepare_calib.ps1 -Source '<...>' -Limit 60
#>
param(
  [string]$Source = $env:RACE_REF,
  [string]$OutRoot = $PSScriptRoot,
  [int]$Limit = 0
)

$ErrorActionPreference = 'Stop'
# 资料包不在仓库里：用 -Source 传（可带 \4.出厂源码\...\images\train），或设 RACE_REF 后由脚本拼
if ($Source -and $Source -notmatch 'images[\\/]train$') {
  $Source = Join-Path $Source '4.出厂源码\程序源码\本地电脑\yolov5\dataset\images\train'
}
if (-not $Source) { throw "请指定训练集目录：-Source '<路径>'，或先设置环境变量 RACE_REF" }
if (-not (Test-Path -LiteralPath $Source)) { throw "训练集目录不存在: $Source" }

$calibDir = Join-Path $OutRoot 'data\Calib'
$listPath = Join-Path $OutRoot 'data\calib_list.txt'
New-Item -ItemType Directory -Path $calibDir -Force | Out-Null
New-Item -ItemType Directory -Path (Split-Path -Parent $listPath) -Force | Out-Null

# 红绿交错，避免分布偏斜
$green = Get-ChildItem -LiteralPath $Source -File -Filter 'green*' | Sort-Object Name
$red   = Get-ChildItem -LiteralPath $Source -File -Filter 'red*'   | Sort-Object Name
Write-Host ("源数据集: green {0} 张, red {1} 张" -f $green.Count, $red.Count)

$picked = New-Object System.Collections.Generic.List[System.IO.FileInfo]
$i = 0
while ($true) {
  $added = $false
  if ($i -lt $green.Count) { $picked.Add($green[$i]); $added = $true }
  if ($i -lt $red.Count)   { $picked.Add($red[$i]);   $added = $true }
  if (-not $added) { break }
  $i++
  if ($Limit -gt 0 -and $picked.Count -ge $Limit) { break }
}
if ($Limit -gt 0 -and $picked.Count -gt $Limit) { $picked = $picked.GetRange(0, $Limit) }

# 复制
Get-ChildItem -LiteralPath $calibDir -File -ErrorAction SilentlyContinue | Remove-Item -Force
foreach ($f in $picked) {
  Copy-Item -LiteralPath $f.FullName -Destination (Join-Path $calibDir $f.Name) -Force
}

# 写列表（相对工程根目录）
$lines = $picked | ForEach-Object { "data/Calib/$($_.Name)" }
$lines | Set-Content -LiteralPath $listPath -Encoding ASCII

Write-Host ("已复制 {0} 张标定图 -> {1}" -f $picked.Count, $calibDir)
Write-Host ("已生成列表 {0} 行 -> {1}" -f $lines.Count, $listPath)
Write-Host ""
Write-Host "提示：如果 xquant 报找不到图片，改用绝对路径（在 xquant 工程根目录执行）："
Write-Host '  $root = (Get-Location).Path.Replace("\","/")'
Write-Host '  (Get-Content data/calib_list.txt) | ForEach-Object { "$root/$_" } | Set-Content data/calib_list.txt'
