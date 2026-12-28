import sys
from pathlib import Path
import numpy as np
import mujoco as mj
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here/'../../HL3606_24/gui'))
from hand_sim import HandSim
print(mj.__version__)
for name in ['compatible','routed']:
    sim=HandSim(650,1.5,.1,profile=here/(name+'_profile.json'))
    c,m,d=sim.controller,sim.model,sim.data
    print(name,m.nq,m.ntendon,m.nu,m.nsite)
    np.testing.assert_allclose(c.takeup({"I_MCP":30})["I_T2"], 1.284328, atol=1e-4)
    assert m.nu==m.ntendon==24 and c.tendons==[m.actuator(i).name for i in range(24)]
    assert np.all(m.actuator_gear[:,0]==-1)
    for i in range(24):
        sim.reset()
        o=sim.step_tension(np.eye(24)[i],1)
        assert max(abs(o['ddq_rad_s2']))>1 and np.isfinite(d.qpos).all()
    for f in 'IMRL':
        for j in ('MCP','PIP','DIP'):
            delta=c.takeup({f+'_'+j:25})
            assert delta[f+'_T4']>0
            if j=='DIP': assert abs(delta[f+'_T5'])<1e-7
            else: assert delta[f+'_T5']<0
    for u in np.linspace(0,1,101):
        d.qpos[:]=m.jnt_range[:,1]*u
        mj.mj_forward(m,d)
        for f in 'IMRL':
            for joint in ['MCP','PIP','DIP']:
                idx=c.joints.index(f+"_"+joint)
                channel=c.tendons.index(f+"_T4")
                base=d.ten_length[channel]
                d.qpos[idx]+=1e-6
                mj.mj_forward(m,d)
                assert d.ten_length[channel]<base
                d.qpos[idx]-=1e-6
                mj.mj_forward(m,d)
    sim.reset()
    for i in range(500):
        angle=(1-np.cos(i*np.pi/50))/2
        obs=sim.step_angles({f+'_'+j:angle*v for f in 'IMRL' for j,v in [('MCP',20),('PIP',30),('DIP',15)]})
        assert np.isfinite(d.qpos).all() and not d.warning.number.any()
        if i==50: print('index at peak (deg)',obs['q_deg'][c.joints.index('I_MCP'):c.joints.index('I_DIP')+1])
    print('passed',obs['time_s'])
