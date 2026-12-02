#!/usr/bin/env python3
"""One operator-invoked finite axis-0 run. No normal motion, homing or auto-retry."""
import argparse,json,re,time,secrets,threading,hashlib
from pathlib import Path
import serial
from serial.tools.list_ports import comports
from r14_preflight import encode,decode
BOARD_SERIAL=__import__('os').environ.get('STEWART_BOARD_SERIAL','')  # the board's USB serial (local setting, never committed)

def fields(line):return dict(re.findall(r"(\w+)=([^,\s]+)",line))
class Console:
 def __init__(self,port,out):
  self.out=out;self.events=[];self.lines=[];self.raw=bytearray();self.pending=bytearray();self.token=0;self.arm_id=0;self.heartbeat=False;self.last_keep=0
  self.s=serial.Serial(port=None,baudrate=115200,timeout=0.01);self.s.port=port;self.s.dtr=True;self.s.rts=False;self.s.open()
 def send(self,cmd):
  self.events.append({'t_ns':time.monotonic_ns(),'direction':'tx','command':cmd});self.s.write(encode(bytes([2])+cmd.encode())+b"\0");self.s.flush()
 def pump(self,seconds=0.02):
  end=time.monotonic()+seconds
  while True:
   if self.heartbeat and self.arm_id and time.monotonic()-self.last_keep>=0.05:
    self.send(f"COM:KEEP {self.token} {self.arm_id}");self.last_keep=time.monotonic()
   chunk=self.s.read(max(1,self.s.in_waiting));self.raw.extend(chunk);self.pending.extend(chunk)
   while 0 in self.pending:
    i=self.pending.index(0);wire=bytes(self.pending[:i]);del self.pending[:i+1]
    if not wire:continue
    try:data=decode(wire)
    except ValueError:
     # e.g. a ROM log line (esp_rom_printf goes past the COBS framing) merged with a frame
     self.events.append({'t_ns':time.monotonic_ns(),'direction':'rx','channel':-1,'undecodable':wire.hex()});continue
    if not data:continue
    if data[0] in (4,5):
     for line in data[1:].decode(errors='replace').splitlines():
      self.events.append({'t_ns':time.monotonic_ns(),'direction':'rx','channel':data[0],'text':line})
      if data[0]==5:
       self.lines.append(line)
       if line.startswith('COM:ACCEPT kind=2 '):self.arm_id=int(fields(line)['arm_id'])
    elif data[0]==3:self.events.append({'t_ns':time.monotonic_ns(),'direction':'rx','channel':3,'payload_hex':data[1:].hex()})
   if time.monotonic()>=end:return
 def query(self,cmd,prefix,timeout=1):
  start=len(self.lines);self.send(cmd);until=time.monotonic()+timeout
  while time.monotonic()<until:
   self.pump()
   for line in self.lines[start:]:
    if line.startswith(prefix):return line
  raise RuntimeError('No reply to '+cmd)
 def com(self):return fields(self.query('COM:STATUS','COM:state='))
 def wait(self,predicate,timeout=2,allow_fault=False):
  until=time.monotonic()+timeout;last={}
  while time.monotonic()<until:
   last=self.com()
   if predicate(last):return last
   if last.get('state')=='6' and not allow_fault:raise RuntimeError('Commission fault: '+str(last))
   self.pump(0.04)
  raise RuntimeError('State wait timed out: '+str(last))
 def close(self):
  self.heartbeat=False
  try:self.send('COM:STOP');self.pump(0.15)
  finally:
   self.s.close();(self.out/'usb-rx.bin').write_bytes(self.raw);(self.out/'events.json').write_text(json.dumps(self.events,indent=2))

class Camera:
 def __init__(self,out,index):
  self.out=out;self.index=index;self.stop=threading.Event();self.started=threading.Event();self.last=0;self.frames=[];self.error=None
  self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
 def run(self):
  import cv2
  c=cv2.VideoCapture(self.index,cv2.CAP_DSHOW);c.set(cv2.CAP_PROP_FRAME_WIDTH,1280);c.set(cv2.CAP_PROP_FRAME_HEIGHT,720)
  writer=None
  try:
   if not c.isOpened():raise RuntimeError('Camera not open')
   while not self.stop.is_set():
    ok,frame=c.read();now=time.monotonic_ns()
    if not ok:raise RuntimeError('Camera read failed')
    if writer is None:
     writer=cv2.VideoWriter(str(self.out/'camera.avi'),cv2.VideoWriter_fourcc(*'MJPG'),30,(frame.shape[1],frame.shape[0]))
     if not writer.isOpened():raise RuntimeError('Video writer failed')
     cv2.imwrite(str(self.out/'camera-first.jpg'),frame)
    writer.write(frame);self.last=time.monotonic();self.frames.append({'frame':len(self.frames),'host_after_read_ns':now});self.started.set()
    if len(self.frames)%15==0:cv2.imwrite(str(self.out/'camera-latest.jpg'),frame)
  except Exception as e:self.error=str(e);self.started.set()
  finally:
   c.release()
   if writer:writer.release()
   (self.out/'camera-times.json').write_text(json.dumps({'index':self.index,'timestamps':'host monotonic after read; capture latency not calibrated; AVI playback rate is nominal only','frames':self.frames,'error':self.error},indent=2))
 def check(self):
  if self.error or time.monotonic()-self.last>0.5:raise RuntimeError('Camera unavailable/stale: '+str(self.error))
 def close(self):self.stop.set();self.thread.join(timeout=5)

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',required=True);ap.add_argument('--counts',type=int,default=0);ap.add_argument('--manual-reference',action='store_true');ap.add_argument('--return-to-reference',action='store_true');ap.add_argument('--arm-check',action='store_true');ap.add_argument('--camera-index',type=int,default=1)
 a=ap.parse_args()
 if abs(a.counts)>350:ap.error('Count cap is 350')
 if (a.counts or a.arm_check) and not a.manual_reference:ap.error('Explicit --manual-reference required')
 out=Path(a.out);out.mkdir(parents=True,exist_ok=False);con=None;cam=None;result={'counts_requested':a.counts,'return_requested':a.return_to_reference,'normal_motion':False,'homing':False,'status':'BLOCKED','runs':[]}
 try:
  ports=[p for p in comports() if p.vid==0x303a and p.pid==0x1001 and p.serial_number==BOARD_SERIAL]
  if len(ports)!=1:raise RuntimeError('USB serial identity not uniquely matched')
  con=Console(ports[0].device,out);con.pump(0.2)
  result['fingerprint']=con.query('FINGERPRINT?','FINGERPRINT:')
  if not result['fingerprint'].startswith('FINGERPRINT:'+BOARD_SERIAL.replace(':','').upper()+','):raise RuntimeError('Wrong MCU')
  result['fixture']=con.query('FIXTURE?','FIXTURE:');fixture=fields(result['fixture'])
  if fixture.get('hall_mask')!='0' or fixture.get('motion_locked')!='1' or fixture.get('estop_present')!='1':raise RuntimeError('Wrong fixture build')
  config=con.query('FIXTURE?','COM_CONFIG:');result['commission_config']=config
  if fields(config).get('axis_mask')!='1' or fields(config).get('move_cap')!='350':raise RuntimeError('Wrong commissioning envelope')
  state=con.com();result['initial']=state
  if state.get('ready')!='1':raise RuntimeError('Engine/pad counter not ready')
  if state.get('raw_estop')!='0':raise RuntimeError('Physical E-stop input open')
  board=fields(con.query('R14:STATUS','R14:iox='));result['board_before']=board
  if board.get('alarms')!='0x00' or board.get('pulse_enable')!='0':raise RuntimeError('Drive alarm or non-inhibited initial state')
  if not(a.counts or a.arm_check):result['status']='PASS_INSPECT';return 0
  cam=Camera(out,a.camera_index);cam.started.wait(timeout=5);cam.check();con.pump(1)
  con.send('R14:FIELD=1');until=time.monotonic()+3
  while True:
   board=fields(con.query('R14:STATUS','R14:iox='))
   if board.get('field_good_local')=='1' and board.get('field_fault')=='0':break
   if time.monotonic()>until:raise RuntimeError('Field rail did not qualify: '+str(board))
   con.pump(0.05)
  result['board_field_on']=board;con.token=secrets.randbelow(0x7ffffffe)+1
  con.send(f'COM:REF {con.token}');con.wait(lambda s:s.get('ref')=='1' and int(s.get('token','0'))==con.token,allow_fault=True)
  sequence=[a.counts] if not a.arm_check else [0]
  if a.return_to_reference and a.counts:sequence.append(-a.counts)
  expected=0
  for number in sequence:
   cam.check();con.heartbeat=True;con.send(f'COM:ARM {con.token}')
   armed=con.wait(lambda s:s.get('state')=='4',timeout=2);con.arm_id=int(armed['arm_id'])
   if number:
    expected+=number;start_ns=time.monotonic_ns();con.send(f'COM:MOVE {con.token} {con.arm_id} {number}')
    until=time.monotonic()+10
    while True:
     cam.check();state=con.com()
     if state.get('state')=='6':raise RuntimeError('Fault during move: '+str(state))
     if state.get('state')=='0' and state.get('reason')=='MOVE_DONE_DISARMED':break
     if time.monotonic()>until:raise RuntimeError('Move wait exceeded bound')
     con.pump(0.04)
    if int(state['pos'])!=expected or int(state['pad'])!=expected or int(state['target'])!=expected:raise RuntimeError('Final count mismatch: '+str(state))
    result['runs'].append({'count':number,'start_host_ns':start_ns,'done_host_ns':time.monotonic_ns(),'final':state})
   else:
    # No step commands. Intentionally stop heartbeats and verify expiry inhibits.
    con.heartbeat=False;con.pump(0.45);state=con.com()
    if state.get('state')!='6' or state.get('pos')!='0' or state.get('pad')!='0':raise RuntimeError('No-motion lease test failed')
    result['runs'].append({'count':0,'final':state,'test':'heartbeat expiry, no movement requested'})
   con.heartbeat=False;con.pump(0.3)
  con.pump(1);cam.check();result['final_board']=fields(con.query('R14:STATUS','R14:iox='));result['status']='PASS_COUNTS' if a.counts else 'PASS_NO_MOTION_WATCHDOG'
  print(json.dumps(result,indent=2));return 0
 except Exception as e:result['error']=str(e);print(json.dumps(result,indent=2));return 1
 finally:
  if con:con.close()
  if cam:cam.close()
  result['files']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in out.iterdir() if p.is_file()}
  (out/'result.json').write_text(json.dumps(result,indent=2))
if __name__=='__main__':raise SystemExit(main())
