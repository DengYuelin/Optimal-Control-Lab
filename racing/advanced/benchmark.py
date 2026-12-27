"""Reproducible experiments for lessons 2.6 onward."""
from pathlib import Path
import sys
import numpy as np
import ocl_race as core
from simulator import Lab, Course, save, lap_table, ROOT


class Bench:
    def __init__(self,folder):
        self.folder = folder
        self.section = Course(np.loadtxt(folder/"section.csv",delimiter=","),False)
        self.lap = Course(lap_table(folder,.75),True)
        self.low = Course(lap_table(folder,.44),True)
        for name,b in (("lap",self.lap),("replan",self.low)):
            np.savetxt(folder/(name+".csv"),b.table,delimiter=",",fmt="%.12g")
        self.lab = Lab()

    def batch(self,prefix,course,specs,seeds,**params):
        results=[]
        for seed in seeds:
            for method,options in specs.items():
                name=f"{prefix}_{method}_{seed}"
                t=self.lab.run(name,method,course,seed=seed,**(params|options))
                t.write(self.folder)
                results.append(t.info)
                save(self.folder/(prefix+".csv"),results)
        return results

    def control(self):
        methods = {"ilqr":dict(mode="offline",iterations=6),
                   "ilqg":dict(mode="offline",noise=.32,iterations=6),
                   "linear":dict(mode="linear"),"nmpc":{}}
        self.batch("control",self.section,methods,[2601,2602,2603],disturbance=.32)
        self.batch("quiet",self.section,methods,[2601])
        timing = {"cold":dict(restart=True),"warm":{},
                  "late":dict(late_at=82),"failed":dict(fail_at=82)}
        self.batch("timing",self.section,timing,[2801],disturbance=.32)

    def planning(self):
        self.batch("plan",self.lap,{"normal":{}},[2901])
        self.batch("surface",self.lap,{"unchanged":{}},[2901],mu=.44)
        self.batch("aware",self.lap,{"oldplan":{}},[2901],mu=.44,nominal=.44)
        self.batch("replanned",self.low,{"speed":{}},[2901],mu=.44,nominal=.44)
        self.batch("contour",self.low,{"fixed":{},"free":dict(free=True)},[2901],
                   mu=.44,nominal=.44,contour=True)
        self.batch("hidden",self.lap,{"fixed":{},"free":dict(free=True)},[2901],
                   mu=.44,nominal=.75,contour=True)


if __name__=="__main__":
    out = Path(sys.argv[1])
    job = sys.argv[2]
    from validate import verify
    verify(out)
    if job=="archive":
        from archive import archive
        archive(out)
        sys.exit(0)
    if job not in ("all","control","planning","aware","learning","verify","sac","blind1","blind2","extra","smoke","fallback"):
        raise ValueError("Unknown experiment")
    if job=="verify":
        sys.exit(0)
    b = Bench(out)
    if job in ("all","fallback"):
        t=b.lab.run("consecutive","fault",b.section,seed=2801,disturbance=.32,
                    fail_at=82,late_at=83)
        if t.info["failures"]!=1 or t.log.late[83]!=1:
            raise RuntimeError("Expected one failure then one missed deadline")
        np.testing.assert_allclose(t.log.brake[82:84],-1.5)
        np.testing.assert_allclose(t.log.sent[82:84],t.log.sent[81])
        t.write(out)
        save(out/"fallback.csv",[t.info])
    if job in ("all","control"):
        b.control()
    if job in ("all","planning"):
        b.planning()
    if job in ("all","learning"):
        from learning import learning_runs
        learning_runs(b)
    if job=="aware":
        b.batch("aware",b.lap,{"oldplan":{}},[2901],mu=.44,nominal=.44)
    if job in ("all","sac","blind1","blind2"):
        from final import blind,sac_runs
        if job in ("all","sac"):
            sac_runs(b)
        for i in (1,2):
            if job in ("all",f"blind{i}"):
                blind(b,i)
    if job in ("all","extra"):
        from diagnostics import extra
        extra(b)
    if job=="all":
        from archive import archive
        archive(out)
    if job=="smoke":
        b.batch("demo",b.section,{"ilqr":dict(mode="offline",iterations=6),
                                  "ilqg":dict(mode="offline",noise=.32,iterations=6),
                                  "linear":dict(mode="linear"),"nmpc":{}},[2601],disturbance=.32)
        b.batch("firstlap",b.lap,{"normal":{},"mpcc":dict(contour=True,free=True)},[2901])
