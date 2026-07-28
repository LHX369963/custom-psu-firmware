import json, os, select, serial, statistics, subprocess, sys, time
from datetime import datetime

BOARD='/dev/ttyUSB0'
METER='/dev/ttyUSB2'
DM='/home/harry/Desktop/instrument-cli/dm40/.venv/bin/dm40'
CURRENT_CODE=1024
POINTS=[0,1024,1536,2048,2560,3072,3584,4095,3072,2048,1024,0]

stamp=datetime.now().astimezone().strftime('%Y%m%d_%H%M%S_%z')
out=f'/home/harry/Desktop/dev-board/power/calibration_voltage_full_{stamp}.jsonl'
records=[]

def wait_obj(proc, wanted, timeout=20):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        ready,_,_=select.select([proc.stdout],[],[],min(.5,end-time.monotonic()))
        if not ready: continue
        line=proc.stdout.readline()
        if not line: raise RuntimeError('dm40 session ended')
        obj=json.loads(line)
        if obj.get('type') in wanted: return obj
    raise TimeoutError(f'dm40 timeout waiting for {wanted}')

def dm_command(proc,obj,wanted):
    proc.stdin.write(json.dumps(obj)+'\n'); proc.stdin.flush()
    return wait_obj(proc,wanted)

def board_set(s,v,i):
    s.reset_input_buffer(); s.write(f'SET {v} {i}\n'.encode()); s.flush()
    end=time.monotonic()+2; data=b''
    while time.monotonic()<end:
        data+=s.read(128)
        if b'\n' in data: break
    text=data.decode('ascii','replace').strip()
    if not text.startswith('OK SET'): raise RuntimeError(f'board rejected SET: {text!r}')

with serial.Serial(BOARD,9600,timeout=.1) as board:
    proc=subprocess.Popen([DM,'--port',METER,'session'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,bufsize=1)
    try:
        dm_command(proc,{'command':'status'},{'status'})
        dm_command(proc,{'command':'mode','name':'dcv'},{'ack'})
        for idx,code in enumerate(POINTS):
            board_set(board,code,CURRENT_CODE)
            time.sleep(5.0)
            values=[]
            for _ in range(5):
                obj=dm_command(proc,{'command':'read'},{'measurement'})
                m=obj['measurement']
                if m.get('overload') or m.get('unit')!='V' or m.get('value') is None:
                    raise RuntimeError(f'invalid measurement: {obj}')
                
                if abs(float(m['value'])) > 30.0: raise RuntimeError('output exceeded 30 V guard')
                values.append(float(m['value']))
                records.append({'timestamp':datetime.now().astimezone().isoformat(),'sequence_index':idx,'voltage_code':code,'current_code':CURRENT_CODE,'measurement':obj})
            print(f'code={code:4d} median={statistics.median(values):.6f} V min={min(values):.6f} max={max(values):.6f}',flush=True)
        # Stability window at midscale of the guarded range.
        board_set(board,512,CURRENT_CODE); time.sleep(1)
        stable=[]
        for _ in range(10):
            obj=dm_command(proc,{'command':'read'},{'measurement'})
            value=float(obj['measurement']['value']); stable.append(value)
            records.append({'timestamp':datetime.now().astimezone().isoformat(),'phase':'stability','voltage_code':512,'current_code':CURRENT_CODE,'measurement':obj})
        print(f'stability code=512 n=10 median={statistics.median(stable):.6f} V min={min(stable):.6f} max={max(stable):.6f}',flush=True)
    finally:
        try:
            board.reset_input_buffer(); board.write(b'ZERO\n'); board.flush(); time.sleep(.2)
            print('output forced to ZERO',flush=True)
        finally:
            proc.terminate()
            try: proc.wait(timeout=2)
            except subprocess.TimeoutExpired: proc.kill()
        with open(out,'w') as f:
            for rec in records: f.write(json.dumps(rec,ensure_ascii=False)+'\n')
        print('record:',out,flush=True)
