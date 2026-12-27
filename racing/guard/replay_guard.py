"""Replay solver outputs through the same C++ handoff, without moving the car."""
import csv
import math
from pathlib import Path
import sys
import numpy as np
import ocl_guard
from simulator import save
from teacher import DATA


def replay(out):
    rows = []
    section = np.loadtxt(DATA/"advanced/section.csv", delimiter=",").tolist()
    for name in ("soft0_2801", "sqp0_2801", "sqp0_2901", "rti0_2901", "mppi1024_2901"):
        guard = ocl_guard.Supervisor(section, False)
        with (DATA/"solvers"/(name+".csv")).open() as stream:
            for i, row in enumerate(csv.DictReader(stream)):
                if row["exitcode"] == "terminal":
                    break
                view = [float(row[k]) for k in ("sh", "yh", "ph", "vh", "dh")]
                request = [float(row[k]) for k in ("steer", "acc")]
                previous = [float(row[k]) for k in ("sent", "brake")]
                # The solver has already handled its internal acceptance checks.
                # Override only the delivery inputs in this counterfactual replay.
                if i == 101:
                    view[2] = math.nan
                decision = guard.decide(view, request, float(row["total"]), i in (82, 83),
                                        i == 120, .02 if i == 138 else -1., False, False)
                guard.accept(decision)
                if decision.status == "ok":
                    np.testing.assert_allclose(decision.sent, previous, rtol=0, atol=1.e-12)
                if i == 81 or decision.status != "ok" or int(row["rejected"]):
                    rows.append(dict(source=name, tick=i, solver=row["exitcode"],
                                     rejected=int(row["rejected"]), reason=decision.status,
                                     originalSteer=previous[0], originalAcc=previous[1],
                                     sent=decision.sent[0], brake=decision.sent[1]))
    save(out/"replay.csv", rows)
    print("Replayed five solver traces. Saved handoffs:", len(rows))


if __name__ == "__main__":
    replay(Path(sys.argv[1]))
