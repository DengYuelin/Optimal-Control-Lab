"""Validate a full experiment tree. Bundle score tables and lossless logs for MATLAB."""
import csv
from pathlib import Path
import shutil
import numpy as np
from scipy.io import savemat,loadmat
from simulator import COLUMNS

COUNTS = dict(control=12, quiet=4, timing=4, fallback=1, plan=1, surface=1, aware=1,
              replanned=1, contour=2, hidden=2, history=2, gpfeedback=10,
              learn=12, sac=4, blind1=18, blind2=18, extra=12)
AUX = ("map","normal","low","lap","replan","section","basis","inverse",
       "memory","slide","prediction","parity")


def read(path):
    with Path(path).open() as f:
        return list(csv.DictReader(f))


def archive(folder):
    out=folder/"bundle"
    out.mkdir(exist_ok=True)
    records={}
    summaries={}
    names=list(COUNTS)+["blind1_practice","blind2_practice"]
    for key in names:
        score=read(folder/f"{key}.csv")
        if not score or (key in COUNTS and len(score)!=COUNTS[key]):
            raise ValueError(f"Missing {key} trials")
        summaries[key]=score
        for row in score:
            name=row["id"]
            if name in records or not name.isidentifier():
                raise ValueError("Unsafe or duplicate trial identifier")
            path=folder/f"{name}.csv"
            with path.open() as f:
                if next(csv.reader(f))!=COLUMNS:
                    raise ValueError(f"Log format {name}")
            data=np.loadtxt(path,delimiter=",",skiprows=1)
            if not np.isfinite(data).all() or len(data)!=int(row["steps"])+1:
                raise ValueError(f"Invalid log {name}")
            a=np.rec.fromarrays(data.T,names=COLUMNS)
            np.testing.assert_allclose(np.diff(a.t)[:-1],.04,atol=1e-8)
            np.testing.assert_allclose(a.t[-1],float(row["seconds"]),atol=1e-8)
            if not 0 < a.t[-1]-a.t[-2] <= .040001:
                raise ValueError("Invalid terminal sample")
            if np.any((a.sent<-.466)|(a.sent>.434)|(abs(a.brake)>6.000001)):
                raise ValueError(f"Control limits {name}")
            if int(a.late.sum())!=int(row['ticksLate']):
                raise ValueError("Deadline accounting")
            for i in np.flatnonzero(a.late):
                expected=[a.sent[i-1],a.brake[i-1]] if i else [0,0]
                np.testing.assert_allclose([a.sent[i],a.brake[i]],expected)
            if row["status"]=="finished":
                target=44 if key in ("control","quiet","timing","gpfeedback","fallback") else 97.84
                if a.s[-1]<target or not np.isfinite(float(row["valid"])):
                    raise ValueError(f"Invalid finish {name}")
            elif np.isfinite(float(row["valid"])):
                raise ValueError("Incomplete runs cannot be ranked by time")
            records[name]=data
    for road in ("blind1","blind2"):
        results=summaries[road]
        practice=summaries[road+"_practice"]
        for name in ("ilqg","gpilqg","mpc","gpmpc","mpcc","gprace","lmpc","fusion","sac"):
            runs=[r for r in results if r["mode"]==name]
            if sorted(r["stage"] for r in runs)!=["first","post"] or runs[0]["seed"]!=runs[1]["seed"]:
                raise ValueError("Missing matched evaluation")
            budget=sum(int(r["steps"]) for r in practice if r["mode"]==name)
            if budget!=1100:
                raise ValueError("Unequal practice")
        history=folder/(road+"_actor")/"adaptation.csv"
        if int(read(history)[0]["interactions"])!=1100:
            raise ValueError("SAC budget mismatch")
        shutil.copyfile(history,out/(road+"_adaptation.csv"))
    for key in (*names,*AUX):
        shutil.copyfile(folder/(key+".csv"),out/(key+".csv"))
    for mode in ("ilqr","ilqg","linear","mpcc","gp","memory","fusion"):
        shutil.copyfile(folder/f"reference-{mode}.csv",out/f"reference-{mode}.csv")
    savemat(out/"traces.mat",dict(columns=",".join(COLUMNS),**records),do_compression=True)
    saved=loadmat(out/"traces.mat")
    for k,v in records.items():
        np.testing.assert_array_equal(saved[k],v)
    print(f"Archive: {len(records)} verified episodes, {sum(len(v)-1 for v in records.values())} control ticks.")
