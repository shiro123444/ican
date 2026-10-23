#!/bin/bash
# 启动被动 ADC 记录器（30 分钟）
pkill -f 'adc_lo[g].py' 2>/dev/null
sleep 1
cd /home/bianbu/racecar || exit 1
setsid nohup python3 adc_log.py /tmp/adc_log.csv 1800 >/tmp/adc_log.out 2>&1 &
sleep 10
echo "=== 进程 ==="
pgrep -af 'adc_lo[g].py' || echo "没起来"
echo "=== 行数 / 内容 ==="
wc -l < /tmp/adc_log.csv
head -2 /tmp/adc_log.csv
tail -2 /tmp/adc_log.csv
echo "=== stderr ==="
cat /tmp/adc_log.out
echo DONE
