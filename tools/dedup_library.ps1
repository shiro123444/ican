#Requires -Version 5.1
<#
.SYNOPSIS
  清理「进迭时空无人车（2026）学习资料」中的重复文件。

.DESCRIPTION
  三重安全策略：
   1) 全盘扫描 >= MinSizeMB 的文件，先按「文件大小」粗分组，
      再用 SHA256 逐一校验，只有【哈希完全一致】的副本才会被处理；
      每组保留按路径排序的第一个。
   2) 归档冗余：已经完全解压出来的 .7z / .zip 归档。
   3) 垃圾文件：.smbdelete* / .DS_Store / Thumbs.db。
  删除方式（默认）：在【原位置】留下一个 Windows 快捷方式(.lnk)指向保留的那一份，
  这样目录结构保持完整，但不再占空间。
  例外：load(1).zip 直接删除，不留快捷方式。
  日志默认保留在同目录 dedup_*.log，便于事后分析。

.PARAMETER Execute
  真正执行。不加该开关时为【预演】，只打印不删除。

.PARAMETER NoShortcut
  删除后不留快捷方式（纯删）。

.PARAMETER MinSizeMB
  参与去重的最小文件大小，默认 5 (MB)。

.EXAMPLE
  powershell -ExecutionPolicy Bypass -File .\tools\dedup_library.ps1
  powershell -ExecutionPolicy Bypass -File .\tools\dedup_library.ps1 -Execute
#>
param(
  [switch]$Execute,
  [switch]$NoShortcut,
  [int]$MinSizeMB = 5,
  [string]$Root = $env:RACE_REF,
  [string]$LogPath
)

$ErrorActionPreference = 'Stop'

# 资料包不在仓库里，路径因机器而异：用 -Root 传，或先设 $env:RACE_REF
if (-not $Root) {
  throw "请指定资料包根目录：-Root '<资料包路径>'，或先设置环境变量 RACE_REF"
}
if (-not (Test-Path -LiteralPath $Root)) { throw "根目录不存在: $Root" }
if (-not $LogPath) {
  $LogPath = Join-Path $PSScriptRoot ('dedup_{0:yyyyMMdd_HHmmss}.log' -f (Get-Date))
}

$mode = if ($Execute) { '执行删除' } else { '预演（不删除）' }
$lines = New-Object System.Collections.Generic.List[string]
function Write-Log([string]$s) {
  $lines.Add($s)
  Write-Host $s
}

$script:Wsh = $null
function New-Lnk([string]$lnkPath, [string]$target, [bool]$isDir) {
  if ($NoShortcut) { return }
  if (-not $script:Wsh) { $script:Wsh = New-Object -ComObject WScript.Shell }
  $parent = Split-Path -Parent $lnkPath
  if ($parent -and -not (Test-Path -LiteralPath $parent)) {
    New-Item -ItemType Directory -Path $parent -Force | Out-Null
  }
  $sc = $script:Wsh.CreateShortcut($lnkPath)
  $sc.TargetPath = $target
  if ($isDir) { $sc.WorkingDirectory = $target }
  $sc.Description = "重复文件，已指向: $target"
  $sc.Save()
}

$script:Freed = [long]0
$script:DeletedCount = 0
$script:LnkCount = 0

Write-Log "=================================================================="
Write-Log "库去重  $mode$(if($NoShortcut){'（不留快捷方式）'}else{'（原位置留快捷方式）'})"
Write-Log "根目录 : $Root"
Write-Log "时间   : $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')"
Write-Log "阈值   : >= $MinSizeMB MB"
Write-Log "日志   : $LogPath"
Write-Log "=================================================================="

# ---------- 1. 同大小 + 同哈希 的重复文件 ----------
Write-Log ""
Write-Log "---------- [1] 哈希校验去重 ----------"

$exclude = '\\(build|install|log|__pycache__)\\'
# 保护名单：这些文件会被程序在运行时按原文件名加载，绝不能用快捷方式替换
$protect = @(
  '\\RedandGreen\\best\.onnx$'
)
$files = Get-ChildItem -LiteralPath $Root -Recurse -File -Force |
  Where-Object {
    $p = $_.FullName
    $_.Length -ge ([long]$MinSizeMB * 1MB) -and
    $p -notmatch $exclude -and
    -not ($protect | Where-Object { $p -match $_ })
  }

Write-Log ("参与扫描的文件: {0} 个，合计 {1:N1} GB" -f $files.Count, (($files | Measure-Object Length -Sum).Sum / 1GB))

$sizeGroups = $files | Group-Object Length | Where-Object { $_.Count -gt 1 }
Write-Log ("同大小候选组: {0} 组" -f $sizeGroups.Count)

foreach ($g in $sizeGroups) {
  $items = $g.Group | Sort-Object FullName
  $hashed = foreach ($it in $items) {
    [pscustomobject]@{
      Path = $it.FullName
      Len  = $it.Length
      Hash = (Get-FileHash -LiteralPath $it.FullName -Algorithm SHA256).Hash
    }
  }
  foreach ($hg in ($hashed | Group-Object Hash)) {
    if ($hg.Count -le 1) { continue }
    # 保留优先级：正名文件(无 "(1)") > 路径字典序
    $keep = $hg.Group |
      Sort-Object @{ Expression = { if ($_.Path -match '\(\d+\)\.[^\\]+$') { 1 } else { 0 } } }, @{ Expression = { $_.Path } } |
      Select-Object -First 1
    Write-Log ""
    Write-Log ("[重复组] {0:N1} MB x {1}   保留: {2}" -f ($keep.Len / 1MB), $hg.Count, $keep.Path)
    foreach ($f in ($hg.Group | Where-Object { $_.Path -ne $keep.Path })) {
      # "xxx(1).mp4" 这类副本：直接删，不留快捷方式
      $direct = ($f.Path -match '\(\d+\)\.[^\\]+$')
      if ($direct) {
        Write-Log ("   * 直接删除（不留快捷方式）: {0}" -f $f.Path)
      } else {
        Write-Log ("   - 删除并建快捷方式: {0}" -f $f.Path)
        Write-Log ("       -> {0}.lnk  ==> {1}" -f $f.Path, $keep.Path)
      }
      if ($Execute) {
        Remove-Item -LiteralPath $f.Path -Force
        if (-not $direct) {
          New-Lnk -lnkPath ($f.Path + '.lnk') -target $keep.Path -isDir $false
          $script:LnkCount++
        }
      }
      $script:Freed += $f.Len
      $script:DeletedCount++
    }
  }
}

# ---------- 2. 冗余归档（已解压） ----------
Write-Log ""
Write-Log "---------- [2] 已解压的冗余归档 ----------"

$archives = @(
  @{ Arc = Join-Path $Root '4.出厂源码.7z';                   Dir = Join-Path $Root '4.出厂源码';                          Lnk = '4.出厂源码（已解压）.lnk' },
  @{ Arc = Join-Path $Root '2.进迭时空MUSE Pi PRO相关资料.7z'; Dir = Join-Path $Root '2.进迭时空MUSE Pi PRO相关资料';        Lnk = '2.进迭时空MUSE Pi PRO相关资料（已解压）.lnk' },
  @{ Arc = Join-Path $Root '4.出厂源码\racecar.zip';          Dir = Join-Path $Root '4.出厂源码\程序源码\车端程序\racecar'; Lnk = 'racecar（已解压）.lnk' }
)
foreach ($a in $archives) {
  if (-not (Test-Path -LiteralPath $a.Arc)) { continue }
  if (-not (Test-Path -LiteralPath $a.Dir)) {
    Write-Log ("   ! 跳过（未找到对应目录，无法确认已解压）: {0}" -f $a.Arc)
    continue
  }
  $cnt = (Get-ChildItem -LiteralPath $a.Dir -Recurse -File -Force -ErrorAction SilentlyContinue | Measure-Object).Count
  if ($cnt -le 20) {
    Write-Log ("   ! 跳过（目录仅 {0} 个文件，疑似解压不完整）: {1}" -f $cnt, $a.Arc)
    continue
  }
  $sz = (Get-Item -LiteralPath $a.Arc).Length
  $lnk = Join-Path (Split-Path -Parent $a.Arc) $a.Lnk
  Write-Log ("   - 删除归档: {0}  ({1:N1} MB)  [已解压 {2} 个文件]" -f $a.Arc, ($sz / 1MB), $cnt)
  Write-Log ("       -> {0}  ==> {1}" -f $lnk, $a.Dir)
  if ($Execute) {
    Remove-Item -LiteralPath $a.Arc -Force
    New-Lnk -lnkPath $lnk -target $a.Dir -isDir $true
    $script:LnkCount++
  }
  $script:Freed += $sz
  $script:DeletedCount++
}

# ---------- 3. 垃圾文件 ----------
Write-Log ""
Write-Log "---------- [3] 垃圾文件 ----------"
$junk = Get-ChildItem -LiteralPath $Root -Recurse -File -Force |
  Where-Object { $_.Name -like '.smbdelete*' -or $_.Name -eq '.DS_Store' -or $_.Name -eq 'Thumbs.db' }
if (-not $junk) { Write-Log "   （无）" }
foreach ($j in $junk) {
  Write-Log ("   - 删除: {0}  ({1:N0} B)" -f $j.FullName, $j.Length)
  if ($Execute) { Remove-Item -LiteralPath $j.FullName -Force }
  $script:Freed += $j.Length
  $script:DeletedCount++
}

# ---------- 4. 清理空目录 ----------
if ($Execute) {
  Write-Log ""
  Write-Log "---------- [4] 清理空目录 ----------"
  $emptyDirs = Get-ChildItem -LiteralPath $Root -Recurse -Directory -Force |
    Sort-Object { $_.FullName.Length } -Descending
  foreach ($d in $emptyDirs) {
    if (-not (Test-Path -LiteralPath $d.FullName)) { continue }
    $child = Get-ChildItem -LiteralPath $d.FullName -Force -ErrorAction SilentlyContinue
    if (-not $child) {
      Write-Log ("   - 删除空目录: {0}" -f $d.FullName)
      Remove-Item -LiteralPath $d.FullName -Force -Recurse
    }
  }
}

# ---------- 汇总 ----------
Write-Log ""
Write-Log "=================================================================="
Write-Log ("{0}：处理 {1} 项，释放 {2:N2} GB ({3:N0} MB)，建立快捷方式 {4} 个" -f `
  $mode, $script:DeletedCount, ($script:Freed / 1GB), ($script:Freed / 1MB), $script:LnkCount)
if (-not $Execute) {
  Write-Log "这是预演。确认无误后执行："
  Write-Log "  powershell -ExecutionPolicy Bypass -File .\tools\dedup_library.ps1 -Execute"
}
Write-Log "=================================================================="

$lines | Set-Content -LiteralPath $LogPath -Encoding UTF8
Write-Host ""
Write-Host "完整日志（保留用于分析）: $LogPath"
