"""SSH-only final step for rcc. The HTTP service has no system power action."""
import argparse
import http.client
import json
import os
import subprocess
from urllib.parse import urlencode


def submit(action, instance, token):
    verb = {'shutdown': 'poweroff', 'reboot': 'reboot'}[action]
    os.sync()
    # Verify the lock on this host after flushing, even when the PC used a proxy.
    conn = http.client.HTTPConnection('127.0.0.1', 8088, timeout=10)
    try:
        query = urlencode({'instance': instance, 'token': token})
        conn.request('POST', '/api/vehicle/power_commit?' + query)
        response = conn.getresponse()
        state = json.loads(response.read())
    finally:
        conn.close()
    if (response.status != 200 or state.get('ok') is not True or state.get('instance') != instance
            or state.get('committed') is not True or state.get('power_locked') is not True
            or state.get('mode') != 'stopped' or state.get('stopping') is not False
            or state.get('cleaning') is not False):
        raise RuntimeError('本机停车锁核验失败，未提交系统命令')
    cmd = ['systemctl', '--no-block', verb]
    if os.geteuid() != 0:
        cmd = ['sudo', '-n', *cmd]
    subprocess.run(cmd, check=True)
    print('RCC_POWER_ACCEPTED', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=('shutdown', 'reboot'))
    parser.add_argument('instance')
    parser.add_argument('token')
    args = parser.parse_args()
    submit(args.action, args.instance, args.token)
