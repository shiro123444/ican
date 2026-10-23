#Requires -Version 5.1
<#
.SYNOPSIS
  修正 dedup_library.ps1 首次运行造成的两处偏差。
.DESCRIPTION
  1) RedandGreen\best.onnx 被替换成 .lnk，会让车端 detect.py 加载模型失败 -> 还原为真实文件。
  2) load(1).zip 被当成"保留项"，而 load.zip 变成了快捷方式 -> 改为保留 load.zip，直接删除 load(1).zip。
  3) 其余 "xxx(1).mp4/avi" 副本：统一改为保留不带 (1) 的正名文件，直接删除 (1) 副本。
#>
param([string]$Base = $env:RACE_REF)

$ErrorActionPreference = 'Stop'
# 资料包路径因机器而异：用 -Base 传，或先设环境变量 RACE_REF
$base = $Base
if (-not $base) { throw "请指定资料包根目录：-Base '<路径>'，或先设置 `$env:RACE_REF" }
if (-not (Test-Path -LiteralPath $base)) { throw "目录不存在: $base" }

function Say($s) { Write-Host $s }

# ---- 1) 还原 RedandGreen/best.onnx ----
$src    = Join-Path $base '4.出厂源码\程序源码\本地电脑\yolov5\runs\train\traffic_light_fp32\weights\best.onnx'
$rgDir  = Join-Path $base '4.出厂源码\程序源码\车端程序\racecar\RedandGreen'
$rgOnnx = Join-Path $rgDir 'best.onnx'
Say "[1] 还原 $rgOnnx"
if (Test-Path -LiteralPath "$rgOnnx.lnk") { Remove-Item -LiteralPath "$rgOnnx.lnk" -Force }
if (-not (Test-Path -LiteralPath $rgOnnx)) { Copy-Item -LiteralPath $src -Destination $rgOnnx -Force }
Say "    源: $src  ($([math]::Round((Get-Item -LiteralPath $rgOnnx).Length/1MB,1)) MB)"

# ---- 2) load.zip / load(1).zip ----
$dlDir = Join-Path $base '1.操作教程与视频\3.部署备份\离线包'
Say "[2] 规范化 load.zip"
if (Test-Path -LiteralPath "$dlDir\load.zip.lnk") { Remove-Item -LiteralPath "$dlDir\load.zip.lnk" -Force }
if (Test-Path -LiteralPath "$dlDir\load(1).zip") {
  if (Test-Path -LiteralPath "$dlDir\load.zip") { Remove-Item -LiteralPath "$dlDir\load.zip" -Force }
  Rename-Item -LiteralPath "$dlDir\load(1).zip" -NewName 'load.zip'
  Say "    load(1).zip  ->  load.zip"
}

# ---- 3) 其它 (1) 副本：保留正名 ----
$pairs = @(
  @{ Plain = Join-Path $base '3.实验案例\1-ros基础讲解\实验六 话题通信\话题通信Python.mp4';        Dup = Join-Path $base '3.实验案例\1-ros基础讲解\实验六 话题通信\话题通信Python(1).mp4' },
  @{ Plain = Join-Path $base '3.实验案例\3-无人驾驶实操\实验二十五 EKF定位算法配置，及里程计标定\里程计标定.mp4'; Dup = Join-Path $base '3.实验案例\3-无人驾驶实操\实验二十五 EKF定位算法配置，及里程计标定\里程计标定(1).mp4' },
  @{ Plain = Join-Path $base '3.实验案例\4-运动控制系统课程\实验三十七 STM32工程创建及工程文件结构，HAL库介绍，GPIO介绍，LED灯硬件设计\STLINK连线.mp4'; Dup = Join-Path $base '3.实验案例\4-运动控制系统课程\实验三十七 STM32工程创建及工程文件结构，HAL库介绍，GPIO介绍，LED灯硬件设计\STLINK连线(1).mp4' },
  @{ Plain = Join-Path $base '3.实验案例\4-运动控制系统课程\实验三十五 开发板简介\代码简介.mp4';                            Dup = Join-Path $base '3.实验案例\4-运动控制系统课程\实验三十五 开发板简介\代码简介(1).mp4' },
  @{ Plain = Join-Path $base '4.出厂源码\程序源码\车端程序\racecar\src\racecar\scripts\video\green.avi';                  Dup = Join-Path $base '4.出厂源码\程序源码\车端程序\racecar\src\racecar\scripts\video\green(1).avi' }
)
Say "[3] 规范化 (1) 副本"
foreach ($p in $pairs) {
  if (Test-Path -LiteralPath "$($p.Plain).lnk") { Remove-Item -LiteralPath "$($p.Plain).lnk" -Force }
  if (-not (Test-Path -LiteralPath $p.Dup)) { Say "    ! 缺少副本: $($p.Dup)"; continue }
  if (Test-Path -LiteralPath $p.Plain) { Remove-Item -LiteralPath $p.Plain -Force }
  Rename-Item -LiteralPath $p.Dup -NewName (Split-Path -Leaf $p.Plain)
  Say "    $((Split-Path -Leaf $p.Dup))  ->  $((Split-Path -Leaf $p.Plain))"
}

Say ""
Say "修正完成。"
