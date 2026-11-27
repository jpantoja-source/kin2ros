import sys, glob, os, shutil, statistics, time
from kin2ros_generator.config_loader import load_config
from kin2ros_generator.pipeline import generate_package
from kin2ros_generator.validate import validate_package
out = sys.argv[1]
shutil.rmtree(out, ignore_errors=True)
for p in sorted(glob.glob("configs/*.yaml")):
    cfg = load_config(p)
    rep = generate_package(cfg, out)
    ts=[]
    for _ in range(30):
        shutil.rmtree(out+"/_t", ignore_errors=True)
        ts.append(generate_package(cfg, out+"/_t").elapsed_seconds*1000)
    shutil.rmtree(out+"/_t", ignore_errors=True)
    v = validate_package(os.path.join(out, cfg.name+"_description"))
    print(f"{os.path.basename(p):20s} k={rep.kappa} ctrl={rep.controller_family:36s} plan={rep.planner_class:18s} files={len(rep.files_written):2d} t={statistics.mean(ts):.2f}+-{statistics.stdev(ts):.2f}ms val={v['passed']}/{v['total']}")
    for k,(ok,msg) in v['results'].items():
        if not ok: print("   FAIL",k,msg)
