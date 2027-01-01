import io
from watch import monitor, FIELDS

def run(kind):
    seconds = [0]
    def sleep(t):
        seconds[0] += t
    def read():
        t = seconds[0]
        if kind == "http" and t == 8:
            raise OSError()
        value = dict.fromkeys(FIELDS, 0)
        value.update(uptime_s=t, keep_awake=1, mcu_alive=1, rx10=t+1, continuous_s=t)
        if kind == 'echo':
            value.update(rx10=1, probes=t)
        if kind == 'drop' and t >= 10:
            value.update(losses=1)
        if kind == 'restart' and t == 8:
            value.update(uptime_s=0)
        if kind == 'heat':
            value.update(heater=1)
        return value
    return monitor(read, 30, io.StringIO(), sleep, lambda: seconds[0])

assert run('good') == 0
for case in ['echo','drop','restart','http']:
    assert run(case)==1
assert run('heat') == 2
def step(kind):
    now = [0]
    def read():
        t = now[0]
        state = dict.fromkeys(FIELDS, 0)
        state.update(uptime_s=int(t), keep_awake=1, mcu_alive=int(t>=2),
                     on_scale=int(2<=t<4), rx10=max(0,int(t*2)-3), continuous_s=max(0,int(t)-2))
        if kind=='timeout' and t>=4:
            state.update(mcu_alive=0, losses=1, rx10=4)
        if kind=='never':
            state.update(on_scale=0)
        if kind=='again' and t>=8:
            state.update(on_scale=1)
        if kind=='silent' and t>=4:
            state.update(rx10=5, rx_age_ms=int((t-4)*1000))
        return state
    def sleep(dt):
        now[0] += dt
    return monitor(read, 30, io.StringIO(), sleep, lambda: now[0], wait_step=10)
assert step('good') == 0
for case in ['timeout','never','again','silent']:
    assert step(case) == 1
print('PASS read-only monitor including negative cases')
