#!/bin/bash
echo "===== 1. /dev 下所有车相关设备 ====="
ls -l /dev/ | grep -iE 'car|imu|encoder|laser|lidar|wheel|mcu|stm' 
echo "--- 全部 tty:"
ls -l /dev/ttyUSB* /dev/ttyACM* /dev/ttyS* 2>/dev/null

echo
echo "===== 2. udev 规则（谁把 ttyUSBx 映射成 /dev/xxx）====="
grep -rhiE 'car|imu|encoder|SYMLINK' /etc/udev/rules.d/ 2>/dev/null
echo "--- (以上为空说明是别的方式) ---"

echo
echo "===== 3. 每个 USB 串口的身份 ====="
for d in /dev/ttyUSB0 /dev/ttyUSB1 /dev/ttyACM0; do
  [ -e "$d" ] || continue
  echo "--- $d"
  udevadm info -q property "$d" 2>/dev/null | grep -E 'ID_VENDOR=|ID_MODEL=|ID_SERIAL=|ID_USB_' 
  echo "    端口: $(udevadm info -q property -n $d 2>/dev/null | grep DEVPATH)"
done

echo
echo "===== 4. 谁占着哪些口 ====="
for d in /dev/ttyUSB0 /dev/ttyUSB1 /dev/ttyACM0; do
  [ -e "$d" ] || continue
  o=$(fuser "$d" 2>/dev/null)
  echo "  $d 被占用: ${o:-无}"
done

echo
echo "===== 5. by-id / by-path（真正识别芯片型号）====="
ls -l /dev/serial/by-id/ 2>/dev/null
ls -l /dev/serial/by-path/ 2>/dev/null

echo
echo "===== 6. pyserial 在不在 ====="
python3 -c "import serial; print('pyserial 有:', serial.__version__)" 2>&1 | head -2

echo
echo "===== 7. 最近 dmesg 里的串口驱动 ====="
dmesg 2>/dev/null | grep -iE 'ch341|cp210|ftdi|acm|ttyUSB|ttyACM' | tail -20
echo DONE
