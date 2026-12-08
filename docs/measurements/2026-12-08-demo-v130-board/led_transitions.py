#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""LED state of oc-stm32g4-demo-crane (v1.3.0 leds_update) from a candump -L log: FAULT = DM1 red stop lamp of 0x27,
WAIT_ENGINE (off) until its first OC_CRANE_VALVES not in STOP (it sends STOP while it waits), RUN after; in RUN, OC_CRANE_VALVES' LMB state. Prints each change (JST)."""
import lzma, sys, time
def u(d,s,n): return (int.from_bytes(d,"little")>>s)&((1<<n)-1)
op = lzma.open if sys.argv[1].endswith(".xz") else open
fault=False; run=False; lmb=None; prev=None
NAME={0:"verde",1:"rojo parpadeo",2:"rojo fijo"}
for line in op(sys.argv[1],"rt"):
    p=line.split()
    if len(p)<3 or "#" not in p[2]: continue
    t=float(p[0].strip("()")); cid,h=p[2].split("#"); cid=int(cid,16); d=bytes.fromhex(h)
    pgn=(cid>>8)&0x3FFFF; sa=cid&0xFF
    if sa!=0x27: continue
    if pgn==0xFECA: fault=((d[0]>>4)&3)==1
    elif pgn==0xFF51:
        lmb=u(d,56,2); run = run or lmb!=2
    else: continue
    if fault: s="rojo fijo (FAULT)"
    elif not run: s="apagado (WAIT_ENGINE; la trama dice "+{0:"NORMAL",1:"WARNING",2:"STOP",3:"n/a",None:"-"}[lmb]+")"
    else: s=NAME.get(lmb,"rojo fijo")
    led=s.split(" (")[0]
    if led!=prev:
        print(time.strftime("%H:%M:%S",time.localtime(t))+f".{int((t%1)*1000):03d} {s}"); prev=led
