#!/usr/bin/env python3
"""Pi-side exclusive USB serial controller. JSON-lines over SSH stdin/stdout.
No ROS, no Hailo, no arm commands; Pico firmware is unchanged.
"""
import argparse, json, math, os, select, signal, sys, time
from pathlib import Path


def wheels(v,w,c):
    return (c['left_forward_sign']*(v-w*c['wheel_separation_m']/2)/c['wheel_radius_m'],
            c['right_forward_sign']*(v+w*c['wheel_separation_m']/2)/c['wheel_radius_m'])


def emit(kind, **fields):
    print(json.dumps({'kind':kind, 'pi_monotonic':time.monotonic(), **fields},allow_nan=False),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',default=str(Path(__file__).with_name('robot_config.json')))
    p.add_argument('--allow-motion',action='store_true')
    p.add_argument('--probe',action='store_true',help='Check stopped Pico telemetry, then exit without moving')
    a=p.parse_args(); c=json.loads(Path(a.config).read_text())
    for k in ('wheel_radius_m','wheel_separation_m','counts_per_wheel_rev','max_v_mps','max_w_rps','max_wheel_rad_s'):
        if not math.isfinite(c[k]) or c[k]<=0: raise ValueError(k)
    if c['left_forward_sign'] not in (-1,1) or c['right_forward_sign'] not in (-1,1): raise ValueError('signs')
    if c['max_v_mps']>.09 or c['max_w_rps']>.15 or c['max_wheel_rad_s']>4: raise ValueError('Conservative hardware limits exceeded')
    import serial
    def interrupted(*_): raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupted); signal.signal(signal.SIGHUP,interrupted)
    # exclusive=True also blocks other cooperating serial clients; stop old nodes first.
    ser=serial.Serial(c['port'],c['baud'],timeout=0,write_timeout=.15,exclusive=True)
    def send(line): ser.write((line+'\n').encode('ascii'))
    def halt(): send('HALT')
    rx=b''; incoming=b''; active=None; last_ping=-math.inf; last_telemetry=-math.inf
    last_send=0.; last_ms=None; tele=None; fault=None; ready=False; opened=time.monotonic()
    try:
        halt(); send('PING')
        while True:
            now=time.monotonic()
            data=ser.read(min(ser.in_waiting,8192))
            rx+=data
            if len(rx)>32768: raise RuntimeError('serial overflow')
            while b'\n' in rx:
                raw,rx=rx.split(b'\n',1); line=raw.decode('ascii','replace').strip(); f=line.split()
                if line.startswith(('FAULT ','ERR ')) or line=='WATCHDOG_STOP':
                    raise RuntimeError('Pico: '+line)
                if len(f)==12 and f[0]=='T':
                    ms=int(f[1]); counts=[int(f[2]),int(f[3])]; vel=[float(f[4]),float(f[5])]
                    if not all(map(math.isfinite,vel)): raise RuntimeError('Invalid telemetry')
                    if last_ms is not None and ms<last_ms: raise RuntimeError('Pico clock reset/wrap: restart test')
                    last_ms=ms; last_telemetry=now; tele=(f[10],f[11],vel)
                    if f[11]!='OK': raise RuntimeError('Latched Pico fault: '+f[11])
                    emit('telemetry',pico_ms=ms,counts=counts,velocity=vel,mode=f[10],fault=f[11])
                    if not ready and f[10]=='STOP' and max(map(abs,vel))<.08:
                        ready=True; emit('ready',config=c,allow_motion=a.allow_motion)
            if ready and a.probe: return
            if not ready and now-opened>5: raise RuntimeError('No stopped/healthy Pico telemetry')
            if ready and now-last_telemetry>.35: raise RuntimeError('Pico telemetry lost')
            if select.select([sys.stdin.fileno()],[],[],0)[0]:
                chunk=os.read(sys.stdin.fileno(),8192)
                if not chunk: break
                incoming+=chunk
                if len(incoming)>32768: raise RuntimeError('input overflow')
                while b'\n' in incoming:
                    raw,incoming=incoming.split(b'\n',1); msg=json.loads(raw); op=msg.get('op')
                    if op=='ping': last_ping=time.monotonic()
                    elif op=='stop':
                        halt(); active=None; emit('stopped')
                    elif op=='quit': return
                    elif op=='run':
                        if not ready or active is not None: raise RuntimeError('not ready or busy')
                        v,w,t=map(float,(msg['v'],msg['w'],msg['duration']))
                        if not all(map(math.isfinite,(v,w,t))) or not 0<t<=60: raise ValueError('bad segment')
                        if (v or w) and not a.allow_motion: raise RuntimeError('motion not armed')
                        if abs(v)>c['max_v_mps'] or abs(w)>c['max_w_rps']: raise ValueError('chassis speed limit')
                        l,r=wheels(v,w,c)
                        if max(abs(l),abs(r))>c['max_wheel_rad_s']: raise ValueError('wheel speed limit')
                        if time.monotonic()-last_ping>.35: raise RuntimeError('heartbeat required')
                        if tele[0]!='STOP' or max(map(abs,tele[2]))>.08: raise RuntimeError('wheels not stationary')
                        # Timing measured locally at Pi; never depend on network latency.
                        line=f'V {l:.5f} {r:.5f}' if v or w else 'HALT'
                        start=time.monotonic(); send(line); last_send=start
                        active=(msg['id'],start,t,line,v,w)
                        emit('started',id=msg['id'],v=v,w=w,raw_wheels=[l,r])
                    else: raise ValueError('unknown op')
            now=time.monotonic()
            if active:
                ident,start,t,line,v,w=active
                if now-last_ping>.4: raise RuntimeError('Laptop heartbeat lost')
                if now-start>=t:
                    halt(); elapsed=time.monotonic()-start; active=None
                    emit('done',id=ident,elapsed_s=elapsed,v=v,w=w)
                elif now-last_send>=.05:
                    send(line); last_send=now
            time.sleep(.005)
    except (KeyboardInterrupt,BrokenPipeError): pass
    except Exception as e:
        try: halt()
        except Exception: pass
        emit('error',message=str(e)); raise
    finally:
        try: halt()
        finally: ser.close()

if __name__=='__main__': main()
