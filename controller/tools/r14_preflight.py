#!/usr/bin/env python3
"""Bounded, read-only R14 USB preflight. Never arms, resets, flashes or moves."""
import argparse
import hashlib
import json
import re
import time
from datetime import datetime, timezone
from pathlib import Path
import serial
from serial.tools.list_ports import comports

QUERIES = (("PROFILE?", "PROFILE:"), ("VERSION?", "VERSION:"),
           ("FINGERPRINT?", "FINGERPRINT:"), ("FIXTURE?", "FIXTURE:"),
           ("R14:STATUS", "R14:"), ("ESTOP?", "ESTOP:"),
           ("CONFIG?", "CONFIG:"), ("INPUT_STAT", "INPUT_STAT:"), ("MSTAT", "MSTAT:"))

def encode(data):
    out=bytearray([0]); index=0; code=1
    for b in data:
        if b:
            out.append(b); code+=1
            if code==255:
                out[index]=code; index=len(out); out.append(0); code=1
        else:
            out[index]=code; index=len(out); out.append(0); code=1
    out[index]=code
    return bytes(out)

def decode(data):
    out=bytearray(); i=0
    while i<len(data):
        code=data[i]; i+=1
        if not code or i+code-1>len(data):
            raise ValueError("invalid COBS frame")
        out.extend(data[i:i+code-1]); i+=code-1
        if code<255 and i<len(data): out.append(0)
    return bytes(out)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--serial",default=__import__("os").environ.get("STEWART_BOARD_SERIAL",""),help="the board's USB serial (default: STEWART_BOARD_SERIAL)")
    ap.add_argument("--out",required=True)
    ap.add_argument("--require-fixture",action="store_true",help="fail if installed firmware lacks FIXTURE?")
    ap.add_argument("--expect-usb-only",action="store_true")
    ap.add_argument("--expect-hall-mask",type=int,choices=range(64))
    ap.add_argument("--expect-estop-present",type=int,choices=(0,1))
    args=ap.parse_args()
    if args.expect_hall_mask is not None or args.expect_estop_present is not None: args.require_fixture=True
    out=Path(args.out); out.mkdir(parents=True,exist_ok=False)
    result={"utc":datetime.now(timezone.utc).isoformat(),"usb_serial":args.serial,
            "operation":"read-only queries","scope":"USB baseline, not motion qualification","disposition":"BLOCKED","errors":[],"checks":{},"fixture_supported":False}
    events=[]; raw=bytearray(); pending=bytearray(); telemetry=[]
    def event(**kw): events.append(dict(host_monotonic_ns=time.monotonic_ns(),**kw))
    try:
        ports=[p for p in comports() if p.vid==0x303a and p.pid==0x1001 and p.serial_number==args.serial]
        if len(ports)!=1: raise RuntimeError("expected exactly one matching USB board; no port opened")
        result["port"]=ports[0].device
        device=serial.Serial(port=None,baudrate=115200,timeout=0.05)
        device.port=ports[0].device; device.dtr=True; device.rts=False
        with device:
            for command,prefix in QUERIES:
                event(direction="tx",command=command)
                device.write(encode(bytes([2])+command.encode())+b"\0"); device.flush()
                deadline=time.monotonic()+2; settle=None; replies=[]
                while time.monotonic()<deadline and (settle is None or time.monotonic()<settle):
                    chunk=device.read(1024)
                    raw.extend(chunk); pending.extend(chunk)
                    while 0 in pending:
                        i=pending.index(0); frame=bytes(pending[:i]); del pending[:i+1]
                        if not frame: continue
                        payload=decode(frame)
                        if not payload: raise ValueError("empty decoded frame")
                        if payload[0] in (4,5):
                            line=payload[1:].decode("utf-8",errors="replace").strip()
                            event(direction="rx",channel=payload[0],text=line)
                            if payload[0]==5:
                                replies.append(line)
                                if line.startswith(prefix) or "ERR" in line: settle=time.monotonic()+0.25
                        elif payload[0]==3:
                            telemetry.append(payload[1:])
                            event(direction="rx",channel=3,length=len(payload)-1,all_zero=not any(payload[1:]))
                matches=[x for x in replies if x.startswith(prefix)]
                result["checks"][command]={"received":bool(matches),"replies":replies}
                if not matches and command!="FIXTURE?": result["errors"].append("missing reply: "+command)
        result["serial_closed"]=True
        lines=[e["text"] for e in events if e.get("channel")==5]
        def require(condition,reason):
            if not condition: result["errors"].append(reason)
        require(any(x=="PROFILE:r14,actuator=step-dir" for x in lines),"profile mismatch")
        require(any(x.startswith("FINGERPRINT:"+args.serial.replace(":","").upper()+",") for x in lines),"fingerprint mismatch")
        status=[x for x in lines if x.startswith("R14:iox=")]
        require(bool(status),"missing board status")
        if status:
            values=dict(re.findall(r"(\w+)=([^ ]+)",status[-1]))
            result["board_status"]=values
            for key,value in {"iox":"1","adc":"1","fresh":"1","pulse_enable":"0","torque_q_all":"0","motion_qualified":"0"}.items():
                require(values.get(key)==value,"unexpected "+key)
            if args.expect_usb_only:
                require(values.get("field_good_local")=="0","field rail unexpectedly good")
                require(int(values.get("vcc5_mv","99999"))<100,"driver rail not USB-only baseline")
                require("ESTOP:state=ACTIVE" in lines,"open-loop E-stop baseline changed")
        fixture=[x for x in lines if x.startswith("FIXTURE:")]
        result["fixture_supported"]=bool(fixture)
        result["fixture_reply"]=fixture[-1] if fixture else None
        if args.require_fixture: require(bool(fixture),"installed firmware lacks FIXTURE?; new image required")
        if fixture:
            pairs=re.findall(r"(\w+)=(-?\d+)",fixture[-1])
            fields=dict(pairs)
            require(len(pairs)==len(fields)==6,"invalid or duplicate fixture fields")
            require(fields.get("rev")=="1","unsupported fixture revision")
            require(fields.get("motion_locked")=="1","expected locked test firmware")
            require(fields.get("hw_estop")=="1" and fields.get("hw_all_torque")=="1","R14 hardware declarations mismatch")
            if args.expect_hall_mask is not None: require(fields.get("hall_mask")==str(args.expect_hall_mask),"configured Hall mask mismatch")
            if args.expect_estop_present is not None: require(fields.get("estop_present")==str(args.expect_estop_present),"configured E-stop presence mismatch")
        motors={}
        for line in lines:
            match=re.fullmatch(r"M([0-5]): pos=(-?\d+) tgt=(-?\d+) init=(\d+)",line)
            if match: motors[int(match[1])]=tuple(map(int,match.groups()[1:]))
        require(len(motors)==6 and all(v==(0,0,1) for v in motors.values()),"engine baseline is not six initialized zero positions/targets")
        result["engine_states"]=motors
        result["telemetry_frames"]=len(telemetry)
        result["all_received_telemetry_zero"]=all(len(t)==48 and not any(t) for t in telemetry)
        require(result["all_received_telemetry_zero"],"nonstationary or unexpected telemetry")
        result["ready_for_fixture_handshake"]=bool(fixture) and not result["errors"]
        result["disposition"]="PASS" if not result["errors"] else "BLOCKED"
    except Exception as exc:
        result["errors"].append(str(exc))
    finally:
        (out/"usb-rx.bin").write_bytes(raw)
        (out/"events.json").write_text(json.dumps(events,indent=2),encoding="utf-8")
        result["files"]={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in out.iterdir() if p.is_file()}
        (out/"result.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
    print(json.dumps(result,indent=2))
    return 0 if result["disposition"]=="PASS" else 1

if __name__=="__main__": raise SystemExit(main())
