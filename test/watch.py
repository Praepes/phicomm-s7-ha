"""Read-only S7 soak. GETs only /api/state and records no weight or credentials."""
import argparse
import csv
import ipaddress
import json
import sys
import time
import urllib.request
from datetime import datetime
from pathlib import Path

FIELDS = ('uptime_s', 'reset_cause', 'wifi_drops', 'heap', 'keep_awake', 'mcu_alive', 'rx10', 'rx_age_ms', 'continuous_s',
          'probes', 'losses', 'rx_errors', 'uart_bytes', 'uart_frames', 'uart_tx', 'last_cmd', 'flags', 'power_hint', 's0', 's1', 'heater',
          'on_scale', 'max_gap_ms', 'resync_count', 'unit_ack')
EXTRA = ('last_ctrl', 'session_ms', 'empty_frames', 'empty_ms', 'max_service_ms', 'max_api_ms', 'max_web_ms')


def monitor(read, duration, out, sleep=time.sleep, clock=time.monotonic, wait_step=0):
    writer = csv.writer(out)
    writer.writerow(['timestamp', 'event', *FIELDS, *EXTRA])
    started = clock()
    waiting = bool(wait_step)
    loaded = False
    first = previous = None
    errors = samples = 0
    while True:
        now = datetime.now().isoformat(timespec='seconds')
        try:
            state = read()
            row = [int(state[key]) for key in FIELDS]
            row.extend(int(state[key]) if key in state else '' for key in EXTRA)
            event = 'OK'
            if state['heater']:
                print('检测到加热输出，停止观察。脚本不会控制加热。')
                return 2
            if not state['keep_awake'] or not state['mcu_alive'] or not 0 <= state['rx_age_ms'] < 5000:
                event = 'NO_RX_OR_HOLD'
            if previous and state['losses'] != previous['losses']:
                event = 'GAP'
            if previous and (state['uptime_s'] < previous['uptime_s'] or state['rx10'] < previous['rx10']):
                event = 'RESET_OR_CONFIG'
            if waiting:
                if loaded and event != 'OK':
                    print('上秤后失去连续数据，未确认下秤', event)
                elif event == 'OK' and loaded and not state['on_scale'] and state['rx10'] > previous['rx10']:
                    started = clock()
                    first = None
                    samples = errors = 0
                    waiting = False
                    print('收到空秤帧，开始计时')
                else:
                    loaded = loaded or (event == 'OK' and bool(state['on_scale']))
                    event = 'WAIT_EMPTY' if loaded else 'WAIT_LOAD'
            elif wait_step and state['on_scale']:
                event = 'LOADED_AGAIN'
            first = first or state
            previous = state
            samples += 1
            writer.writerow([now, event, *row])
            if wait_step and not event.startswith('WAIT_') and event != 'OK':
                print('未证实下秤后持续唤醒', event)
                return 1
            if event != 'OK' and not waiting:
                errors += 1
        except (ValueError, KeyError, TypeError, OSError) as exc:
            errors += 1
            writer.writerow([now, 'HTTP_OR_FORMAT', *([''] * (len(FIELDS)+len(EXTRA)))])
            print('无法获取 串口诊断状态', type(exc).__name__)
            if waiting and loaded:
                return 1
        out.flush()
        remaining = (wait_step if waiting else duration) - (clock() - started)
        if remaining <= 0 or (not samples and errors >= 3):
            break
        sleep(min(0.5 if waiting else 2, remaining))
    if waiting:
        print('未收到有效空秤帧' if loaded else '未观察到上秤')
        return 1
    ok = (samples >= 2 and errors == 0 and previous['rx10'] > first['rx10']
          and previous['continuous_s'] >= duration - 3)
    print('连续收帧通过' if ok else '未证实持续唤醒', '样本数', samples, '异常数', errors)
    return 0 if ok else 1


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('ip', type=ipaddress.IPv4Address)
    ap.add_argument('--seconds', type=int, default=600)
    ap.add_argument('--wait-step', type=int, default=0, help='先等上秤和真实空秤帧，指定最长等待秒数')
    args = ap.parse_args()
    if not args.ip.is_private or args.seconds < 10 or args.wait_step < 0:
        ap.error('请指定秤的局域网 IP，时长至少 10 秒')
    class NoRedirect(urllib.request.HTTPRedirectHandler):
        def redirect_request(self, *args):
            return None
    client = urllib.request.build_opener(urllib.request.ProxyHandler({}), NoRedirect())
    def fetch():
        # Let one synchronous scan complete without abandoning the connection.
        with client.open(f'http://{args.ip}/api/state', timeout=5) as response:
            return json.loads(response.read(4096))
    path = Path('s7-' + datetime.now().strftime('%Y%m%d-%H%M%S') + '.csv')
    print('记录到', path.resolve())
    with path.open('x', newline='', encoding='utf-8-sig') as f:
        sys.exit(monitor(fetch, args.seconds, f, wait_step=args.wait_step))
