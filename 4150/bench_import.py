"""Time scene.add_entity for a single in-memory URDF. No solver steps or rendering."""

import json
from time import perf_counter_ns
from statistics import median, quantiles

import genesis as gs

from reproduce import rig


def run():
    gs.init(backend=gs.cpu, precision="64", logging_level="error")
    print("Loaded", gs.__file__, gs.__version__)
    elapsed = []
    for iteration in range(55):
        scene = gs.Scene(show_viewer=False)
        try:
            morph = gs.morphs.URDF(file=rig(True), fixed=True, merge_fixed_links=False)
            start = perf_counter_ns()
            robot = scene.add_entity(morph)
            ms = (perf_counter_ns() - start) / 1e6
            if iteration == 0:
                print("Owner", [link.name for link in robot.desc.links if link.vgeoms])
            if iteration >= 5:
                elapsed.append(ms)
        finally:
            scene.destroy()
    gs.destroy()
    print(json.dumps(elapsed))
    print("n, median, quartiles (ms)", len(elapsed), median(elapsed), quantiles(elapsed, n=4))


if __name__ == "__main__":
    run()
