#!/usr/bin/env python3
"""Regenerate standalone keeper motions from the original unmodified Webots SideStepLeft.

Keeps both alternating original support/swing phases. Mirrors the original for
RIGHT so both sides have matching 3.37s cycles. Limits every motor position and
instantaneous commanded speed to the values from this project's NaoV6.proto.
Does not claim 3D physical step distance; only Webots GPS can measure that.
"""
import math
from pathlib import Path

BASE = Path(__file__).resolve().parent
SOURCE = BASE / 'SideStepLeftOriginal.motion'
DEST = BASE / 'webots/controllers/clean_keeper'
RATE = 1.46        # 4.92s native motion -> 3.37s; safe within motor speed
ROLL_SPREAD = 1.10 # modest differential roll extension, not whole-body lean
LEG_NAMES = [
    'LHipYawPitch','LHipRoll','LHipPitch','LKneePitch','LAnklePitch','LAnkleRoll',
    'RHipYawPitch','RHipRoll','RHipPitch','RKneePitch','RAnklePitch','RAnkleRoll',
]
LIMITS = {
    'LHipYawPitch':(-1.14529,0.740718,4.16174),
    'RHipYawPitch':(-1.14529,0.740718,4.16174),
    'LHipRoll':(-0.379435,0.79046,4.16174),
    'RHipRoll':(-0.738274,0.449597,4.16174),
    'LAnkleRoll':(-0.397761,0.768992,4.16174),
    'RAnkleRoll':(-0.768992,0.397761,4.16174),
    'LHipPitch':(-1.77378,0.48398,6.40239),
    'RHipPitch':(-1.77378,0.48398,6.40239),
    'LKneePitch':(-0.0923279,2.11255,6.40239),
    'RKneePitch':(-0.0923279,2.11255,6.40239),
    'LAnklePitch':(-1.18952,0.922747,6.40239),
    'RAnklePitch':(-1.1863,0.932005,6.40239),
}


def parse_source(text):
    lines=text.splitlines()
    assert lines[0].startswith('#WEBOTS_MOTION,V1.0,')
    names=lines[0].split(',')[2:]
    rows=[]
    for ln in lines[1:]:
        if not ln.strip():
            continue
        elems=ln.split(',');hh,mm,ms=map(int,elems[0].split(':'))
        t=(hh*60+mm)*1000+ms
        assert len(elems)==len(names)+2
        rows.append((t,{name:float(val) for name,val in zip(names,elems[2:])}))
    assert len(rows)>100 and rows[0][0]==0
    return rows


def cap(name,v):
    lo,hi,vel=LIMITS[name]
    pad=0.003
    return min(hi-pad,max(lo+pad,v))


def make_row(values,right):
    # Same REAL, originally designed, swing phases. Increasing each foot roll
    # relative to the other (not body lean) slightly lengthens the reach.
    v={k:values[k] for k in LEG_NAMES}
    spread=(v['LHipRoll']-v['RHipRoll'])*0.5*(ROLL_SPREAD-1.0)
    v['LHipRoll']+=spread;v['RHipRoll']-=spread
    v['LAnkleRoll']-=spread;v['RAnkleRoll']+=spread
    if right:
        mirrored={}
        for suffix in ['HipYawPitch','HipPitch','KneePitch','AnklePitch']:
            mirrored['L'+suffix]=v['R'+suffix]
            mirrored['R'+suffix]=v['L'+suffix]
        for suffix in ['HipRoll','AnkleRoll']:
            mirrored['L'+suffix]=-v['R'+suffix]
            mirrored['R'+suffix]=-v['L'+suffix]
        v=mirrored
    return {k:cap(k,v[k]) for k in LEG_NAMES}


def format_time(milliseconds):
    milliseconds=int(milliseconds)
    mm,rem=divmod(milliseconds,60000)
    ss,ms=divmod(rem,1000)
    return '%02d:%02d:%03d'%(mm,ss,ms)


def create_files():
    rows=parse_source(SOURCE.read_text(encoding='utf-8'))
    outputs=[]
    for direction in ('Left','Right'):
        frames=[]
        for t,values in rows:
            frames.append((int(round(t/RATE)),make_row(values,direction=='Right')))
        assert all(b[0]>a[0] for a,b in zip(frames,frames[1:]))
        max_percent=0.0
        for (_,va),(tb,vb) in zip(frames,frames[1:]):
            pass
        for (ta,va),(tb,vb) in zip(frames,frames[1:]):
            for name in LEG_NAMES:
                actual=abs(vb[name]-va[name])/((tb-ta)/1000.)
                pct=actual/LIMITS[name][2]
                max_percent=max(max_percent,pct)
                if pct>0.995:
                    raise AssertionError('%s motor speed exceed %s: %.1f%%'%(direction,name,100*pct))
        content=['#WEBOTS_MOTION,V1.0,'+','.join(LEG_NAMES)]
        for i,(t,v) in enumerate(frames):
            content.append(','.join([format_time(t),'Wide_%s_%03d'%(direction,i)] +
                                    ['%.6f'%v[name] for name in LEG_NAMES]))
        path=DEST / ('SideStep%sContinuous.motion'%direction)
        path.write_text('\n'.join(content)+'\n',encoding='utf-8')
        print('%s: %d poses, %.3fs, worst commanded speed %.1f%% motor rating'%
              (direction,len(frames),frames[-1][0]/1000.,100*max_percent))
        outputs.append(path)
    return outputs


if __name__=='__main__':
    create_files()
