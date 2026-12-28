#!/usr/bin/env python3
"""Repeat the mission and score it against Gazebo ground truth (evaluation only).

  evaluate.py --runs 10            run missions one after another, then summarise
  evaluate.py --score RUN_DIR ...  summarise existing runs
Odd runs use the default block position, even runs a random one (fixed seed).
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import random
import statistics
import subprocess
import sys
import numpy as np
import yaml

ROOT=Path(__file__).resolve().parent
wrap=lambda a:np.arctan2(np.sin(a),np.cos(a))


def rows(path):
    with open(path) as f:return list(csv.DictReader(f))


def score(run):
    """Metrics of one run directory; None where the run ended before producing them."""
    run=Path(run);rep=json.loads((run/'report.json').read_text());pad=yaml.safe_load((ROOT/'config/mission_training.yaml').read_text())['drop_pad']
    out={'run':run.name,'status':rep['status'],'last_step':list(rep['steps'])[-1] if rep['steps'] else None,'error':'; '.join(rep['errors'])}
    gt=rows(run/'evidence/ground_truth.csv');keys=('sim_time','x','y','z','yaw')
    G={n:np.array([[float(r[k]) for k in keys] for r in gt if r['object']==n]) for n in ('robot1','mission_red_block')}
    R,B=G['robot1'],G['mission_red_block']
    if not len(R) or not len(B):return out
    out['block_start_xy']=B[0,1:3].round(3).tolist();yaw=np.unwrap(R[:,4])
    robot=lambda t:np.c_[np.interp(t,R[:,0],R[:,1]),np.interp(t,R[:,0],R[:,2]),np.interp(t,R[:,0],yaw)]
    P=np.array([[float(v) for v in r.values()] for r in rows(run/'pose_estimates.csv')]) if (run/'pose_estimates.csv').exists() else np.empty((0,7))
    if len(P):
        g=robot(P[:,0])
        for name,c in (('amcl',1),('odom_ekf',4)):
            e=np.hypot(P[:,c]-g[:,0],P[:,c+1]-g[:,1]);out[name+'_rmse_m']=float(np.sqrt((e**2).mean()));out[name+'_max_m']=float(e.max());out[name+'_yaw_rmse_rad']=float(np.sqrt((wrap(P[:,c+2]-g[:,2])**2).mean()))
    V=np.array([[float(r[k]) for k in ('sim_time','x_base','y_base')] for r in rows(run/'evidence/vision.csv') if r['color']=='red'])
    if len(V):
        g=robot(V[:,0]);dx=np.interp(V[:,0],B[:,0],B[:,1])-g[:,0];dy=np.interp(V[:,0],B[:,0],B[:,2])-g[:,1];c,s=np.cos(g[:,2]),np.sin(g[:,2])
        e=np.hypot(V[:,1]-(c*dx+s*dy),V[:,2]-(-s*dx+c*dy));speed=np.abs(np.interp(V[:,0],R[1:,0],np.diff(yaw)/np.maximum(np.diff(R[:,0]),1e-3)))
        still=speed<.05
        out['vision_frames']=len(e);out['vision_median_err_m']=float(np.median(e))
        if still.any():out['vision_static_median_err_m']=float(np.median(e[still]));out['vision_static_p95_err_m']=float(np.percentile(e[still],95))
    out['block_max_height_m']=float(B[:,3].max());out['delivery_err_m']=float(math.dist(B[-1,1:3],pad[:2])) if 'delivery_verified' in rep['steps'] else None
    # Independent verdict from physics alone: lifted, then resting on the floor inside the pad.
    out['ground_truth_success']=bool(B[:,3].max()>.25 and abs(B[-1,3]-.10)<.02 and math.dist(B[-1,1:3],pad[:2])<.20)
    if len(P):out['mission_time_s']=float(P[-1,0]-P[0,0])
    return out


def summary(results):
    ok=[r for r in results if r['status']=='PASS'];s={'runs':len(results),'mission_pass':len(ok),'ground_truth_success':sum(bool(r.get('ground_truth_success')) for r in results)}
    for k in ('vision_static_median_err_m','vision_static_p95_err_m','amcl_rmse_m','amcl_max_m','odom_ekf_rmse_m','odom_ekf_max_m','delivery_err_m','mission_time_s'):
        v=[r[k] for r in results if r.get(k) is not None]
        if v:s[k]={'n':len(v),'mean':statistics.mean(v),'min':min(v),'max':max(v)}
    return s


def main():
    p=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter);p.add_argument('--runs',type=int,default=10);p.add_argument('--seed',type=int,default=4509);p.add_argument('--domain',type=int,default=91);p.add_argument('--out',type=Path,default=ROOT/'results');p.add_argument('--score',nargs='+',type=Path);a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=True);results=[]
    def save():
        (a.out/'evaluation.json').write_text(json.dumps({'summary':summary(results),'runs':results},indent=2)+'\n')
        keys=sorted({k for r in results for k in r},key=lambda k:(k!='run',k!='status',k))
        with (a.out/'evaluation.csv').open('w',newline='') as f:w=csv.DictWriter(f,keys);w.writeheader();w.writerows(results)
    if a.score:results=[score(r) for r in a.score];save();print(json.dumps(summary(results),indent=2));return 0
    rng=random.Random(a.seed)
    for i in range(a.runs):
        env=dict(os.environ);env.pop('MISSION_RED_XY',None)
        if i%2:env['MISSION_RED_XY']=f'{rng.uniform(-3.25,-2.95):.3f},{rng.uniform(-4.38,-4.12):.3f}'
        before=set((ROOT/'runs').glob('*_final_*'));subprocess.run([sys.executable,str(ROOT/'final_project.py'),'--headless','--domain',str(a.domain)],env=env,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        new=sorted(set((ROOT/'runs').glob('*_final_*'))-before)
        if not new:print(f'run {i+1}: did not start',flush=True);continue
        try:r=score(new[-1])
        except Exception as e:r={'run':new[-1].name,'status':'SCORE_ERROR','error':repr(e)}
        results.append(r);save();print(f"run {i+1}/{a.runs}: {r['status']} last={r.get('last_step')} block={r.get('block_start_xy')} delivery_err={r.get('delivery_err_m')} {r['error']}",flush=True)
    print(json.dumps(summary(results),indent=2));return 0

if __name__=='__main__':raise SystemExit(main())
