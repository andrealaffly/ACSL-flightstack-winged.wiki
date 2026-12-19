#!/usr/bin/env python3
"""Compare complete QUADM bean records on the specified 1 ms grid. No plant or protocol inference."""
from pathlib import Path
import argparse, csv, json, sys
import numpy as np
import pandas as pd
from dataclasses import dataclass
from copy import deepcopy

MASS=1.28941154
LOW=1.031529232
GEO='MRAC_GEOMETRIC'
LAB='LAB_QUADM'
HYB='NMPC_HYBRID'
MODES={'equivalence':[GEO,LAB], 'gain':[GEO,GEO], 'mass':[LAB]*4,
       'compare':[GEO,'NMPC'], 'reset':[HYB]*2, 'fixed':[LAB,LAB]}
ORDER={'gain':'stock A, stock B', 'equivalence':'stock A, patch 01',
       'mass':'patch 02 nominal/off nominal/on low/off low/on',
       'fixed':'patch 02 nominal/off nominal/on', 'compare':'geometric, standalone NMPC',
       'reset':'NMPC_HYBRID off, on'}
TIME='Controller Time [s]'
MOT=[f'Normalized Thrust {k} [-]' for k in range(1,5)]
def xyz(q,u):return [f'{q} {k} [{u}]' for k in 'xyz']
POS=xyz('Position','m')
VEL=xyz('Velocity','m/s')
CMD=xyz('User Position','m')
INPUT=CMD+xyz('User Velocity','m/s')+xyz('User Acceleration','m/s^2')
BASE=xyz('mu_baseline','N')
ADAPT=xyz('mu_adaptive','N')
TOTAL=xyz('mu_I','N')
def check(flag,why):
    if not flag:raise ValueError(why)
def read_json(p):
    def reject(s):raise ValueError('invalid JSON value '+s)
    def unique(pairs):
        d=dict(pairs)
        check(len(d)==len(pairs),'repeated JSON key')
        return d
    data=json.loads(p.read_text(),parse_constant=reject,object_pairs_hook=unique)
    json.dumps(data,allow_nan=False)
    return data
@dataclass
class Record:
    folder:Path
    d:pd.DataFrame
    flight:dict
    gains:dict

def load(p,kind,n):
    file=p/'controller_log.log'
    expected=read_json(Path(__file__).with_name('headers.json'))[GEO if kind==LAB else kind]
    with file.open(newline='') as f:
        rows=csv.reader(f,skipinitialspace=True)
        for i,r in enumerate(rows):
            check(len(r)==len(expected)+2 and r[0].strip().startswith('[') and
                  r[0].strip().endswith(']') and not r[-1].strip(),f'{file} line {i+1}: layout')
            if i==0:check([s.strip() for s in r[1:-1]]==expected,f'{file}: wrong schema')
    d=pd.read_csv(file,skipinitialspace=True,keep_default_na=False).iloc[:,1:-1].astype(float)
    check(len(d)==n and np.isfinite(d.to_numpy()).all(),f'{file}: row count or nonfinite value')
    t=d[TIME].to_numpy()
    check(min(abs(t[0]),abs(t[0]-.001))<=2e-6 and abs(t[-1]-15.2)<=.002001 and
          np.allclose(t,t[0]+np.arange(n)*.001,rtol=0,atol=2e-6),f'{file}: expected complete 1 ms grid')
    cfg=read_json(p/'params/flight_main_params.json')
    check(cfg['MotorFailureParams']['enabled'] is False,f'{file}: motor loss must be off')
    return Record(p,d,cfg,read_json(p/'params'/f'gains_{kind}.json'))

def same(a,b,name,tol=1e-6):
    check(np.allclose(a,b,rtol=0,atol=tol),f'{name}: mismatch, max |delta| {np.max(np.abs(np.asarray(a)-np.asarray(b))):.7g}')

def settings(r,mode,index):
    g=deepcopy(r.gains)
    if mode=='gain':
        k=g['TRANSLATIONAL']['KP_translational']
        check(k['scaling_coef']==1 and k['matrix'][0][0]==[18.5,20.35][index], 'unexpected gain case')
        k['matrix'][0][0]=18.5
    if mode in ('mass','fixed'):
        c=g['TRANSLATIONAL']
        m=c.pop('assumed_mass_kg')
        on=c.pop('outer_adaptation_enabled')
        check(type(m) in (int,float) and abs(m-[MASS,MASS,LOW,LOW][index])<1e-10 and
              on is bool(index%2), 'wrong mass/adaptation case or order')
        if not on:
            same(r.d[ADAPT],0,'fixed adaptive force',1e-8)
            same(r.d[BASE],r.d[TOTAL],'fixed baseline and total force')
            same(r.d.filter(regex='^(K_hat_x|K_hat_r|Theta_hat)_translational index-'),0,'frozen outer estimates',1e-8)
        elif np.max(np.abs(r.d[ADAPT].to_numpy()))==0:
            print('  Outer adaptive force stayed zero. Check excitation and dead-zone modulation.')
    if mode=='reset':
        c=g['HYBRID']
        check(c.pop('use_hybrid') is bool(index),'wrong reset switch or order')
        d=r.d
        flags=d['Hybrid Reset Triggered [-]'].to_numpy()
        check(np.isin(flags,[0.,1.]).all(),'nonbinary reset flag')
        same(d['Number of Hybrid Resets [-]'],np.cumsum(flags),'reset count',0)
        t=d[TIME].to_numpy()
        events=t[flags==1]
        check(index==1 or len(events)==0,'reset in disabled case')
        check(np.all(np.diff(events)>=c['dwell_time']-2e-6),'dwell interval violated')
        last=d['Time of Last Hybrid Reset [s]'].to_numpy()
        same(last,np.maximum.accumulate(np.where(flags==1,t,-float(c['dwell_time']))),'last event time',2e-6)
        print('  Events [s]',events.tolist())
        for tag in ['Outer','Inner']:
            solved=d[tag+' NMPC Solved [-]'].to_numpy()
            check(np.isin(solved,[0.,1.]).all(),'nonbinary solve flag')
            print(' ',tag,'solve calls',int(solved.sum()))
    return g

def analyse(a):
    check(a.steps>1,'supply an independently established positive step count')
    check(len({(p/'controller_log.log').resolve() for p in a.runs})==len(a.runs),'reuse of the same log')
    runs=[load(p,k,a.steps) for p,k in zip(a.runs,MODES[a.mode])]
    first=runs[0]
    r0=None
    for i,r in enumerate(runs):
        check(first.flight==r.flight,'flight settings differ')
        same(first.d[[TIME]+INPUT],r.d[[TIME]+INPUT],'time or user translation')
        same(first.d[POS+VEL].iloc[0],r.d[POS+VEL].iloc[0],'initial position or velocity')
        if a.mode=='reset':same(first.d['User Yaw [rad]'],r.d['User Yaw [rad]'],'yaw')
        print(r.folder)
        g=settings(r,a.mode,i)
        if i==0:r0=g
        elif a.mode!='compare':check(g==r0,'uncontrolled gain difference')
    if a.mode=='equivalence':
        for cols,name in ((POS,'position [m]'),(VEL,'velocity [m/s]'),(MOT,'motor commands')):
            delta=np.abs(first.d[cols].to_numpy()-runs[1].d[cols].to_numpy())
            i,j=np.unravel_index(np.argmax(delta),delta.shape)
            print(name,'max |delta|',delta[i,j],cols[j],'at',first.d[TIME].iat[i],'s')
            same(first.d[cols],runs[1].d[cols],name,1e-5)
        print('Same-host numerical comparison passed for the declared channels.')
    rms=[]
    for r in runs:
        d=r.d
        t=d[TIME].to_numpy()
        move=(t>=-1e-9)&(t<=7.2+1e-9)
        hover=(t>=8.2-1e-9)&(t<9.2-1e-9)
        e=d[POS].to_numpy()-d[CMD].to_numpy()
        err=np.linalg.norm(e[move],axis=1)
        rms.append(float(np.sqrt(np.mean(err**2))))
        ux=e[move,0]
        duration=d['Algorithm Execution Time [us]'].to_numpy()
        print(r.folder,'moving RMS / peak 3D [m]',rms[-1],err.max(),
              'RMS / peak x [m]',np.sqrt(np.mean(ux**2)),np.max(abs(ux)))
        print('  Peak |height error| [m]',np.abs(e[move,2]).max(),'late-hover mean height error [m]',-e[hover,2].mean())
        print('  Moving motor minima / maxima',d.loc[move,MOT].min().tolist(),d.loc[move,MOT].max().tolist())
        print('  Internal duration median / p95 / max [us]',np.percentile(duration,[50,95,100]))
    if a.mode=='mass':
        off,on=rms[2]-rms[0],rms[3]-rms[1]
        print('Moving RMS penalty, off / on / difference in penalties [m]',off,on,on-off)
    if a.plot:
        import matplotlib.pyplot as plt
        fig,axs=plt.subplots(3,1,sharex=True,figsize=(10,8),layout='constrained')
        for i,r in enumerate(runs):
            d=r.d
            label=str(i+1)+' '+r.folder.parent.name+'/'+r.folder.name
            for ax,y in zip(axs,[d[POS[0]]-d[CMD[0]],d[CMD[2]]-d[POS[2]],d[MOT].max(axis=1)]):
                ax.plot(d[TIME],y,label=label,linewidth=1.2)
        for ax,title in zip(axs,('x error [m]','height error [m]','largest motor command')):
            ax.set_ylabel(title)
            for s in [7.2,9.2,13.2]:ax.axvline(s,color='#aaa',lw=.7)
        axs[0].legend(fontsize=8)
        axs[-1].set_xlabel('Controller time [s]')
        fig.savefig(a.plot,dpi=150)
    print('Check trajectory bytes, yaw, full initial state, peer identity, replies and post-wrapper signals separately.')
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    subs=p.add_subparsers(dest='mode',required=True)
    for mode,kinds in MODES.items():
        sp=subs.add_parser(mode,help=ORDER[mode],description=ORDER[mode])
        sp.add_argument('--steps',type=int,required=True)
        sp.add_argument('--plot',type=Path)
        sp.add_argument('runs',type=Path,nargs=len(kinds))
    try:analyse(p.parse_args())
    except (ValueError,OSError,KeyError,TypeError,IndexError,csv.Error) as exc:sys.exit(f'Cannot score: {exc}')
