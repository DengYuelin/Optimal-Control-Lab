"""Drive the INI ego plant from a MATLAB decision loop over local files.

The Linux process advances only on a new, complete command. Lead geometry,
laser synthesis and planning remain with the MATLAB trial in the launch frame.
"""
import errno
import os
from pathlib import Path
import secrets
import sys
import time

import numpy as np
from experiment import make_world


def publish(path, line, token):
    """Rename a closed file. A Windows reader can briefly block replacement."""
    tmp = path.with_name(token + ".tmp")
    tmp.write_text(line + "\n", encoding="ascii")
    until = time.monotonic() + 5
    while True:
        try:
            os.replace(tmp, path)
            return
        except PermissionError:
            if time.monotonic() >= until:
                raise
            time.sleep(.002)


def receive(path, number):
    until = time.monotonic() + (180 if number == 1 else 90)
    while time.monotonic() < until:
        try:
            row = path.read_bytes()
        except OSError as exc:
            # DrvFS may return ENODATA between truncation and the first byte.
            if exc.errno not in (errno.ENOENT, errno.EACCES, errno.ENODATA):
                raise
            row = b""
        # MATLAB truncates before each write. A final LF completes one row.
        if row.endswith(b"\n") and row.count(b"\n") == 1:
            fields = row.split()
            if fields and float(fields[0]) == number:
                request = np.array([float(x) for x in fields[1:]])
                if not request.size or not np.isfinite(request).all():
                    raise ValueError(f"Invalid request {number}")
                return request
        time.sleep(.001)
    raise TimeoutError(f"Waiting for request {number} in {path}")


def main(repo):
    folder = repo / "results/traffic"
    folder.mkdir(parents=True, exist_ok=True)
    # A decimal ID within the exact integer range of a MATLAB double.
    token = str(10**14 + secrets.randbelow(9 * 10**14))
    source = folder / f"{token}-in.csv"
    sink = folder / f"{token}-out.csv"
    origin = np.loadtxt(repo / "data/RCA2/advanced/lap.csv", delimiter=",", max_rows=1)[1:4]
    a = origin[2]
    rotation = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    lr = .12137
    world, initial, idx, wheel = make_world(dict(
        dt=.01, Ts=.04, lr=lr, steer=[-.466, .434], x0=[0., 0., 0., 0.]))
    car = world.agents[0]

    def state():
        if car.in_collision or not np.isfinite(car.state).all():
            raise RuntimeError("INI wall contact or non-finite state")
        cx, cy, heading, v = car.state[idx]
        x, y = rotation.T @ (np.array([cx, cy]) - origin[:2])
        psi = heading - a
        return [x - lr*np.cos(psi), y - lr*np.sin(psi), psi, v, car.state[wheel]]

    publish(folder / "ready.txt", token, token)
    print("Traffic plant ready", token, flush=True)
    number = 1
    started = False
    while True:
        try:
            request = receive(source, number)
            op = request[0]
            if op == 0 and request.size == 5:
                x, y, psi, v = request[1:]
                cx, cy = origin[:2] + rotation @ [x, y]
                reset = initial.copy()
                reset[0, idx] = [cx+lr*np.cos(psi+a), cy+lr*np.sin(psi+a), psi+a, v]
                world.reset(initial_states=reset)
                world.check_map_collision()
                started = True
                values = state()
            elif op == 1 and request.size == 3 and started:
                values = []
                for _ in range(4):
                    result = world.step(request[None, 1:].copy())
                    if result["terminated"] or result["collisions"][0]:
                        raise RuntimeError(f"INI terminated at request {number}")
                    values.extend(state())
            elif op == 2 and request.size == 1:
                values = []
            else:
                raise ValueError(f"Unexpected request {number}: {request}")
        except Exception:
            publish(sink, f"{number} -999", token)
            raise
        publish(sink, " ".join("%.17g" % x for x in [number, *values]), token)
        if op == 2:
            print("Traffic plant finished", number, "requests")
            return
        number += 1


if __name__ == "__main__":
    main(Path(sys.argv[1]))
