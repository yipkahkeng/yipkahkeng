#!/usr/bin/env python3
"""Run without Webots to check packaging, motion limits, and loop logic.

This DOES NOT simulate physics. A successful check is not proof of a physical
save or physical sidestep. For that see '[CLEAN KEEPER GPS]' in Webots.
"""
import importlib.util
import math
import sys
import types
from pathlib import Path

R=Path(__file__).resolve().parent
K=R/'webots/controllers/clean_keeper'
assert (R/'webots/protos/NaoV6.proto').exists()
assert (R/'webots/protos/RobocupSoccerBall.proto').exists()
assert (R/'webots/worlds/clean_keeper_max_sidestep.wbt').exists()

# Import the public controller's pure logic without needing Webots installed.
mock=types.ModuleType('controller')
mock.Robot=type('Robot',(),{})
mock.Motion=type('Motion',(),{})
sys.modules['controller']=mock
sys.path.insert(0,str(K))
spec=importlib.util.spec_from_file_location('clean_keeper_check',K/'clean_keeper.py')
mod=importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

assert mod.predicted_y([(0.,1.65,-.95)])==-0.323
obs=[(0.15*i,1.65+0.9*.15*i,-.95+0.24*.15*i) for i in range(6)]
assert -0.39 < mod.predicted_y(obs) < -0.28
assert mod.predicted_y([(0.,1.65,0.85)]) > 0.0

# Source was a physical two-phase sidestep from user's Webots archive.
import make_motions
for direction in ('Left','Right'):
    file=K/('SideStep%sContinuous.motion'%direction)
    lines=file.read_text(encoding='utf8').splitlines()
    assert lines[0]=='#WEBOTS_MOTION,V1.0,'+','.join(make_motions.LEG_NAMES)
    lastt=-1
    old=None
    assert len(lines)>100
    for line in lines[1:]:
        tokens=line.split(',');m,s,ms=map(int,tokens[0].split(':'))
        tm=60*m+s+ms/1000.
        assert tm>lastt
        joint=dict(zip(make_motions.LEG_NAMES,map(float,tokens[2:])))
        for name,value in joint.items():
            low,high,limit=make_motions.LIMITS[name]
            assert low<=value<=high,(direction,name,value)
            if old is not None:
                assert abs(value-old[name])/(tm-lastt)<=limit*.997,(direction,name,tm)
        lastt=tm
        old=joint
    assert 3.3<lastt<3.5
    print('PASS: %s motion = %.3f sec, valid joints and motor speeds'%(direction,lastt))

# Prove loop logic never stops at its first, second or third motion boundary
# when camera input temporarily drops out and GPS has not reached target.
class MotionMock:
    def __init__(self):
        self.play_count=0;self.stop_count=0
    def setLoop(self,value):
        self.loop=value
    def play(self):
        self.play_count+=1
    def stop(self):
        self.stop_count+=1
    def isOver(self):
        return False
    def getDuration(self):
        return 3370
class RobotMock:
    def __init__(self):
        self.t=.90
    def getTime(self):return self.t
class GPSMock:
    def getValues(self):return [3.95,0.,.31]
robot=RobotMock();g=mod.Keeper.__new__(mod.Keeper)
g.robot=robot;g.gps=GPSMock();g.start_y=None;g.fallen=False;g.target_y=-.33
g.last_target_at=2.;g.motors={};g.motion=None;g.motion_name=None
g.motion_start=None;g.last_cycle=-1;g.last_print=-1e9
g.last_progress_check=None;g.motions={'Left':MotionMock(),'Right':MotionMock()}
g.observe=lambda t,p:None
import contextlib, io
with contextlib.redirect_stdout(io.StringIO()):
    for tm in [1.,2.,3.,4.,5.,6.,7.]:
        robot.t=float(tm)
        g.tick()
assert g.motions['Left'].play_count==1, 'sidestep was restarted unexpectedly'
assert g.motions['Left'].stop_count==0, 'sidestep was cancelled at a cycle boundary'
assert g.motion_name=='Left'
assert g.last_cycle>=1
print('PASS: uninterrupted loop crosses multiple gait boundaries (mock, not physics)')
print('ALL OFFLINE CHECKS PASSED. PHYSICAL WEBOTS RESULT IS STILL UNVERIFIED.')
