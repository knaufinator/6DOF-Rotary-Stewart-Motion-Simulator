#!/usr/bin/env python3
"""Offline apparent arm rotation from recorded camera frames; not calibrated angle metrology."""
import argparse,json,re,csv
from pathlib import Path
import cv2,numpy as np
import r14_gear   # build 31: pulses per degree of the run (its record or --gear), never a constant

def main():
 ap=argparse.ArgumentParser();ap.add_argument('run');ap.add_argument('--gear',type=int,choices=(1,2),default=None,help='build 31: the drive gear of the run when result.json names none');a=ap.parse_args();root=Path(a.run)
 result=json.loads((root/'result.json').read_text());ppd=r14_gear.pulses_per_deg(a.gear) if a.gear else r14_gear.from_record(result,2);timestamps=json.loads((root/'camera-times.json').read_text())['frames'];events=json.loads((root/'events.json').read_text())
 roi=(800,210,1270,400);x,y,x1,y1=roi;capture=cv2.VideoCapture(str(root/'camera.avi'));frames=[]
 while True:
  ok,im=capture.read()
  if not ok:break
  frames.append(cv2.cvtColor(im[y:y1,x:x1],cv2.COLOR_BGR2GRAY))
 capture.release();times=np.array([v['host_after_read_ns'] for v in timestamps[:len(frames)]],dtype=np.int64);runs=result['runs'];start=runs[0]['start_host_ns'];done=runs[0]['done_host_ns'];reverse=runs[1]['start_host_ns'];finish=runs[1]['done_host_ns']
 def mean_between(lo,hi):
  ids=np.flatnonzero((times>=lo)&(times<=hi))
  if len(ids)<3:raise RuntimeError('Not enough plateau frames')
  return np.mean([frames[i] for i in ids],axis=0).astype(np.float32)/255,len(ids)
 ref,n0=mean_between(start-800000000,start-100000000);peak,n1=mean_between(done+100000000,reverse-100000000);returned,n2=mean_between(finish+100000000,finish+800000000)
 def register(gray):
  warp=np.eye(2,3,dtype=np.float32)
  try:
   cc,warp=cv2.findTransformECC(ref,gray,warp,cv2.MOTION_EUCLIDEAN,(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,50,1e-6),None,5)
   return {'ecc':float(cc),'image_rotation_deg':float(np.degrees(np.arctan2(warp[1,0],warp[0,0]))),'xy_translation_px':warp[:,2].tolist()}
  except cv2.error:return None
 peak_fit=register(peak);return_fit=register(returned)
 baseline_ids=np.flatnonzero((times>=start-800000000)&(times<=start-100000000));noise=[]
 for ids in np.array_split(baseline_ids,8):
  if len(ids):
   fit=register(np.mean([frames[i] for i in ids],axis=0).astype(np.float32)/255)
   if fit:noise.append(fit['image_rotation_deg'])
 trace=[]
 for i in range(0,len(frames),5):
  fit=register(frames[i].astype(np.float32)/255)
  trace.append({'host_ns':int(times[i]),'time_s':float((times[i]-start)/1e9),'apparent_angle_deg':-fit['image_rotation_deg'] if fit else None,'ecc':fit['ecc'] if fit else None})
 with (root/'camera-angle.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(trace[0]));w.writeheader();w.writerows(trace)
 samples=[];truncated=0
 for e in events:
  line=e.get('text','')
  if not line.startswith('COM:state='):continue
  fields=dict(re.findall(r'(\w+)=([^ ]+)',line))
  if len(line)>=255:truncated+=1
  samples.append({'host_ns':e['t_ns'],'time_s':(e['t_ns']-start)/1e9,'commanded_pulses':int(fields['target']),'engine_pulses':int(fields['pos']),'pad_pulses':int(fields['pad'])})
 with (root/'counts.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(samples[0]));w.writeheader();w.writerows(samples)
 summary={'pulses_per_deg':ppd,'commanded_peak_deg':runs[0]['count']/ppd,'camera_peak':peak_fit,'camera_return':return_fit,'static_registration_noise_std_deg':float(np.std(noise,ddof=1)),'plateau_frame_counts':[n0,n1,n2],'roi_xyxy':roi,'frames':len(frames),'mean_read_interval_ms':float(np.mean(np.diff(times))/1e6),'truncated_status_lines':truncated,'timing':('Device-time tails are truncated; use host monotonic timestamps only. ' if truncated else 'No status truncation detected; analysis uses host monotonic timestamps. ')+'Camera times are after-read; capture/USB delay not calibrated. AVI rate is nominal, not measured frame timing.','angle_limits':'ECC Euclidean image rotation of visible arm ROI, image sign reversed to match positive pulse direction; perspective, lens distortion and mechanical datum not calibrated. Static noise is not a total angle-accuracy bound.','results':[{'counts':r['count'],'host_send_to_done_s':(r['done_host_ns']-r['start_host_ns'])/1e9,'pad_final':r['final']['pad'],'engine_final':r['final']['pos']} for r in runs]}
 (root/'validation.json').write_text(json.dumps(summary,indent=2))
 composite=np.hstack([ref,peak,returned]);cv2.imwrite(str(root/'arm-before-out-return.png'),np.clip(composite*255,0,255).astype(np.uint8))
 try:
  import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
  fig,ax=plt.subplots(figsize=(10,4));ax.step([s['time_s'] for s in samples],[s['pad_pulses']/ppd for s in samples],where='post',label='STEP-pad count / configured pulses per degree',color='black')
  valid=[v for v in trace if v['apparent_angle_deg'] is not None];ax.plot([v['time_s'] for v in valid],[v['apparent_angle_deg'] for v in valid],label='Apparent camera rotation (uncalibrated)',color='#0072b2',alpha=.85)
  ax.set(xlabel='Host monotonic time from first move send (s)',ylabel='Angle (degrees)',title=f"Axis 0: {runs[0]['count']} pulses out and back; no Hall reference")
  ax.grid(alpha=.25);ax.legend(fontsize=8);fig.text(.01,.01,'Timing uses host receipt/read timestamps. Camera perspective and latency are not calibrated.',fontsize=8);fig.tight_layout(rect=(0,.05,1,1));fig.savefig(root/'validation.png',dpi=150);plt.close(fig)
 except ImportError:summary['plot']='matplotlib unavailable'
 print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
