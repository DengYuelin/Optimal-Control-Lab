"""Post-hoc slide ablation and independent frozen actor retest. No further training."""
import numpy as np
from simulator import save, DT
from final import POLICY,initial_models


def segment(t,mu):
    # Reconstruct the INI Pacejka branch at each tick, for scoring only.
    # Acceleration range +/-6 and forward speed below v_switch in this bend.
    a=t.log
    select=(a.s>=10)&(a.s<=15)
    if not np.any(select) or max(a.s)<15:
        raise RuntimeError("Incomplete bend")
    i=np.where(select)[0]
    v=a.v[i]
    if min(v)<=0 or max(v)>=7.319:
        raise RuntimeError("Check speed-dependent longitudinal limits")
    gravity=9.81
    ax=np.clip(a.brake[i],-mu*gravity,mu*gravity)
    ax=np.clip(ax-.1447*gravity*v/np.hypot(v,.05),-mu*gravity,mu*gravity)
    load=2.975*(gravity*.13463+ax*.047)/.256
    slip=-np.arctan2(a.vy[i]-.12137*a.yawRate[i],v)
    b=5.104*slip
    force=mu*load*np.sin(1.767*np.arctan(b-.004749*(b-np.arctan(b))))
    force*=np.sqrt(np.maximum(1-(ax/(mu*gravity))**2,1e-4))
    sliding=np.abs(a.slip[i])>.18
    cuts=np.flatnonzero(np.diff(np.r_[False,sliding,False]))
    longest=np.max(cuts[1::2]-cuts[::2],initial=0)*DT
    cross=lambda s:np.interp(s,a.s,a.t)
    return dict(id=t.info['id'],mu=mu,nominal=t.info['nominal'],entry=v[0],exit=v[-1],
                sector=cross(15)-cross(10),peakBeta=max(abs(a.slip[i])),longest=longest,
                rearPeak=max(abs(force)),lap=t.info["valid"])


def extra(b):
    gp,_=initial_models(b.folder,b.lap.end)
    slides=[]
    retests=[]
    for index,mu in enumerate((.53,.48),start=1):
        for nominal,label in ((.75,"loose"),(.55,"reserve")):
            tag=f"slide{index}_{label}"
            t=b.lab.run(tag,label,b.lap,seed=1600+index,mu=mu,nominal=nominal,
                        contour=True,free=True,gp=gp)
            t.write(b.folder)
            slides.append(segment(t,mu))
            retests.append(t.info)
        for stage,actor in (("first",POLICY),("post",b.folder/f"blind{index}_actor"/"sac.txt")):
            for seed in (1661,1662):
                key=f"check{index}_{stage}_{seed}"
                t=b.lab.run(key,stage,b.lap,seed=seed,mu=mu,actor=actor)
                t.write(b.folder)
                retests.append(t.info)
    save(b.folder/"slide.csv",slides)
    save(b.folder/"extra.csv",retests)
