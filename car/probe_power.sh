#!/bin/bash
# 全面排查"能不能从软件读到电池电压"（只读，不改任何东西）
echo "########## 0. 板子型号 ##########"
cat /proc/device-tree/model 2>/dev/null; echo
uname -a

echo
echo "########## 1. power_supply（标准电量接口）##########"
ls -l /sys/class/power_supply/ 2>&1
for d in /sys/class/power_supply/*; do
  [ -e "$d" ] || continue
  echo "--- $d"
  cat "$d/type" 2>/dev/null
  cat "$d/uevent" 2>/dev/null
done

echo
echo "########## 2. hwmon（温度/电压传感器）##########"
for d in /sys/class/hwmon/hwmon*; do
  [ -e "$d" ] || continue
  echo "--- $d  name=$(cat $d/name 2>/dev/null)"
  for f in "$d"/*; do
    b=$(basename "$f")
    case "$b" in
      in*|curr*|power*|name) echo "    $b = $(cat "$f" 2>/dev/null)" ;;
    esac
  done
done

echo
echo "########## 3. IIO ADC（SoC/PMIC 内部 ADC）##########"
for d in /sys/bus/iio/devices/iio:device*; do
  [ -e "$d" ] || continue
  echo "--- $d"
  echo "    name      = $(cat "$d/name" 2>/dev/null)"
  echo "    of_node   = $(readlink -f "$d/of_node" 2>/dev/null)"
  for f in "$d"/in_*; do
    [ -e "$f" ] || continue
    echo "    $(basename "$f") = $(cat "$f" 2>/dev/null)"
  done
done

echo
echo "########## 4. I2C 总线（有没有电量计芯片）##########"
ls -l /dev/i2c-* 2>&1
for t in i2cdetect i2cget i2cdump; do printf "  %-10s: %s\n" "$t" "$(command -v $t 2>/dev/null || echo 无)"; done
python3 -c "import smbus;  print('  python smbus : 有')" 2>/dev/null || echo "  python smbus : 无"
python3 -c "import smbus2; print('  python smbus2: 有')" 2>/dev/null || echo "  python smbus2: 无"

echo
echo "########## 5. 串口设备（底盘 MCU / 可能回报电压）##########"
ls -l /dev/car /dev/serial* /dev/ttyUSB* /dev/ttyACM* 2>&1
echo "--- udev:"
udevadm info -q property /dev/car 2>&1 | head -20

echo
echo "########## 6. 内核日志里的电池/ADC 线索 ##########"
dmesg 2>/dev/null | grep -iE 'batt|volt|adc|ina2|gauge|fuel' | tail -25

echo
echo "########## 7. 设备树里搜 adc / battery / volt ##########"
find /proc/device-tree -maxdepth 4 -iname '*adc*' -o -maxdepth 4 -iname '*batt*' -o -maxdepth 4 -iname '*volt*' 2>/dev/null | head -30

echo
echo "########## 8. 有没有别的现成电压读数（regulator / soc / thermal）##########"
for d in /sys/class/regulator/regulator.*; do
  [ -e "$d" ] || continue
  n=$(cat "$d/name" 2>/dev/null)
  v=$(cat "$d/microvolts" 2>/dev/null || echo -)
  echo "  $n = $v uV"
done | head -40
echo "--- thermal:"
for d in /sys/class/thermal/thermal_zone*; do
  [ -e "$d" ] || continue
  echo "  $(cat $d/type 2>/dev/null) = $(cat $d/temp 2>/dev/null)"
done

echo
echo "########## 9. 当前驱动在跑吗（决定能否测串口回报）##########"
pgrep -af racecar_driver_node 2>/dev/null || echo "  底盘驱动没在跑"
echo "DONE"
