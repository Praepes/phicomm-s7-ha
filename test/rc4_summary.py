"""Summarize RC4 trials without retaining weight or credentials."""
import csv, sys
from pathlib import Path
source=Path(sys.argv[1])
with source.open() as f:
 rows=[r for r in csv.DictReader(f) if r.get('fw')=='1.1.0-rc4']
assert rows and all(int(a['uptime_s'])<=int(b['uptime_s']) and int(a['rx10'])<=int(b['rx10']) for a,b in zip(rows,rows[1:]))
with source.with_suffix('.summary.csv').open('w',newline='') as f:
 w=csv.writer(f)
 w.writerow('trial first profile S0 phase flags loaded frames span_ms empty_frames empty_ms cmd12 cmd13 probes errors heater'.split())
 p=rows[0]
 for i in range(int(rows[-1]['losses'])):
  active=[r for r in rows if int(r['losses'])==i and r['mcu_alive']=='1']
  q=next(r for r in rows if int(r['losses'])==i+1)
  def seq(k):
   return '/'.join(dict.fromkeys(format(int(r[k]),'02X') for r in active))
  def delta(k):return int(q[k])-int(p[k])
  w.writerow([i+1,active[0]['time'] if active else '?',seq('profile'),seq('s0'),seq('phase'),seq('flags'),seq('on_scale'),delta('rx10'),q['session_ms'],q['empty_frames'],q['empty_ms'],delta('ctrl12'),delta('ctrl13'),delta('probes'),delta('rx_errors'),seq('heater')])
  p=q
print(source.with_suffix('.summary.csv').read_text())
