#!/usr/bin/env python3
"""Report-only calibration from recorded tag views. No configuration or state writes."""
import json
import math
from pathlib import Path
import sys
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import mapping, mapcorrect, housegraph
from robot.posegraph import Trail, wrapd

IDS = ['20261114-090000', '20261114-090100', '20261115-090000', '20261115-090100']


def fit_line(x, y):
    a = np.c_[x, np.ones(len(x))]
    return np.linalg.lstsq(a, y, rcond=None)[0][0]


def global_fit(sessions, trails, selected=None):
    data=[]
    for k,(s,tr) in enumerate(zip(sessions,trails)):
        if selected is not None and k not in selected: continue
        raw=np.array(tr.raw); dh=np.diff(np.unwrap(raw[:,2])); h=raw[:-1,2]
        d=np.diff(raw[:,:2],axis=0)
        local=np.c_[np.cos(h)*d[:,0]+np.sin(h)*d[:,1],-np.sin(h)*d[:,0]+np.cos(h)*d[:,1]]
        buckets={}
        for r in s['sightings']:
            if r['dist']>3000 or tr.index_at(r['t']) is None: continue
            buckets.setdefault((r['id'],r['t']//500),r)
        rows=list(buckets.values()); indices=np.array([np.searchsorted(tr.t,r['t']) for r in rows])
        q=np.array([[170+r['dist']*math.cos(math.radians(r['brg'])),r['dist']*math.sin(math.radians(r['brg']))] for r in rows])
        groups=[np.array([i for i,r in enumerate(rows) if r['id']==tid]) for tid in sorted({r['id'] for r in rows})]
        data.append((raw,dh,local,indices,q,groups))
    def residual(x):
        scale,gyro,ox,oy=x; out=[]
        for raw,dh,local,indices,q,groups in data:
            h=raw[0,2]+np.r_[0,np.cumsum(dh*gyro)]
            c,z=np.cos(h),np.sin(h)
            delta=local*scale
            pos=np.vstack(([0,0],np.cumsum(np.c_[c[:-1]*delta[:,0]-z[:-1]*delta[:,1],z[:-1]*delta[:,0]+c[:-1]*delta[:,1]],axis=0)))
            v=q-[ox,oy]; a=c[indices];b=z[indices]
            est=pos[indices]+np.c_[a*v[:,0]-b*v[:,1],b*v[:,0]+a*v[:,1]]
            for ids in groups:
                e=est[ids];out.extend(((e-np.median(e,axis=0))/100).ravel())
        return np.array(out)
    x=np.array([1.,1.,0.,0.]); step=np.array([1e-5,1e-6,.01,.01])
    for it in range(40):
        r=residual(x);w=1/np.sqrt(1+(r/2)**2)
        J=np.column_stack([(residual(x+np.eye(4)[i]*step[i])-r)/step[i] for i in range(4)])
        a=J*w[:,None];b=r*w
        dx=np.linalg.lstsq(a,-b,rcond=None)[0]
        old=np.sum(np.log1p((r/2)**2)); accepted=False
        for damp in [1,.5,.25,.1,.03]:
            trial=x+dx*damp; cost=np.sum(np.log1p((residual(trial)/2)**2))
            if cost<old: x=trial;accepted=True;break
        if not accepted or np.max(np.abs(dx)/[.01,.001,10,10])<1e-4:break
    return dict(distance_scale=float(x[0]),gyro_scale=float(x[1]),pivot_offset_mm=x[2:].tolist(),residual_median_mm=float(np.median(abs(residual(x)))*100))


def main():
    sessions = [mapping.load_session(mapping.find_session(s)) for s in IDS]
    distance = []
    gyro = []
    pivots = []
    trails = []
    for sid, s in zip(IDS, sessions):
        tr = Trail(sid, s['trail'], s['fixes']); trails.append(tr)
        # Straight, moving windows in raw odometry, independent of POSE SETs.
        for tid in sorted({r['id'] for r in s['sightings']}):
            rows = sorted([r for r in s['sightings'] if r['id'] == tid and r['dist'] <= 3000 and tr.raw_at(r['t'])], key=lambda r:r['t'])
            groups=[]; cur=[]
            for r in rows:
                pose=tr.raw_at(r['t'])
                if cur and (r['t']-cur[-1]['t'] > 400 or abs(wrapd(math.degrees(pose[2]-tr.raw_at(cur[0]['t'])[2]))) > 3 or r['t']-cur[0]['t'] > 5000):
                    groups.append(cur);cur=[]
                cur.append(r)
            groups.append(cur)
            for rows in groups:
                if len(rows)<8: continue
                t=np.array([r['t'] for r in rows],float);t-=t.mean()
                raw=np.array([tr.raw_at(r['t'])[:2] for r in rows])
                moved=np.linalg.norm(raw[-1]-raw[0])
                if moved<300: continue
                truth=np.array([[r['dist']*math.cos(math.radians(r['brg'])),r['dist']*math.sin(math.radians(r['brg']))] for r in rows])
                ratio=np.linalg.norm(fit_line(t,truth))/np.linalg.norm(fit_line(t,raw))
                residual=truth-(np.c_[t,np.ones(len(t))]@np.linalg.lstsq(np.c_[t,np.ones(len(t))],truth,rcond=None)[0])
                rms=float(np.sqrt(np.mean(residual**2)))
                distance.append(dict(session=sid,tag=tid,t0=rows[0]['t'],t1=rows[-1]['t'],moved_mm=float(moved),fit_mm=rms,scale=float(ratio)))
        # Independent panorama/tag groups: unknown tag facing and local angle bias
        # are absorbed by a group intercept. Only nearby tag angles are used.
        for p in s['places']:
            for tid in sorted({r['id'] for r in s['sightings']}):
                rows = [r for r in s['sightings'] if r['id'] == tid and p['t'] <= r['t'] <= p['t_end'] and r['dist'] <= 2000 and r.get('tpose') and tr.raw_at(r['t'])]
                if len(rows) < 8: continue
                h = np.unwrap([tr.raw_at(r['t'])[2] for r in rows])
                # Use trail's integrated heading to preserve full rotations across view gaps.
                rh = np.unwrap(np.array(tr.raw)[:,2]); x = np.interp([r['t'] for r in rows], tr.t, rh)
                y = np.array([math.radians(wrapd(-math.degrees(math.atan2(r['dist']*math.sin(math.radians(r['brg'])),170+r['dist']*math.cos(math.radians(r['brg']))))-math.degrees(tr.raw_at(r['t'])[2]))) for r in rows])
                span = np.ptp(x)
                if span >= math.radians(35):
                    gyro.append(dict(session=sid, place=p['id'], tag=tid, span_deg=float(np.degrees(span)), scale=1+float(fit_line(x,y))))
                # Fit camera-derived rear axle locus to a fixed body offset rotating
                # around a stationary pivot. Offset is relative to reported origin.
                theta = np.radians([r['tpose'][2] for r in rows]); xy=np.array([r['tpose'][:2] for r in rows])
                if np.ptp(np.unwrap(theta)) < math.radians(35): continue
                A=[]; b=[]
                for a, v in zip(theta,xy):
                    c,z=math.cos(a),math.sin(a)
                    A.extend([[1,0,c,-z],[0,1,z,c]]); b.extend(v)
                sol=np.linalg.lstsq(A,b,rcond=None)[0]
                rms=float(np.sqrt(np.mean((np.array(A)@sol-b)**2)))
                pivots.append(dict(session=sid,place=p['id'],tag=tid,offset_mm=sol[2:].tolist(),rms_mm=rms))
    def summary(rows,key):
        v=np.array([r[key] for r in rows]); rng=np.random.default_rng(6)
        boots=np.median(rng.choice(v,(4000,len(v))),axis=1)
        return dict(n=len(v),median=float(np.median(v)),interval95=np.percentile(boots,[2.5,97.5]).tolist(),range=[float(v.min()),float(v.max())]) if len(v) else None
    ds=summary(distance,'scale'); gs=summary(gyro,'scale')
    joint=global_fit(sessions,trails)
    loo=[global_fit(sessions,trails,[j for j in range(4) if j!=i]) for i in range(4)]

    effects=[]
    for sid,s,tr in zip(IDS,sessions,trails):
        lc=housegraph.loop_closure(s,mapping.load(),s['info']['home_tag'])
        # Apply each factor to local raw increments from the last home fix.
        # This is a counterfactual replay, not a pose-graph refit.
        t0=lc['last_fix_before_leaving_t']; t1=lc['t_return']
        a=int(np.searchsorted(tr.t,t0)); b=int(np.searchsorted(tr.t,t1))
        raw=np.array(tr.raw); d=np.diff(raw[:,:2],axis=0); dh=(np.diff(raw[:,2])+np.pi)%(2*np.pi)-np.pi
        hs=raw[:-1,2]; local=np.c_[np.cos(hs)*d[:,0]+np.sin(hs)*d[:,1],-np.sin(hs)*d[:,0]+np.cos(hs)*d[:,1]]
        outcomes={}
        for name,scale,turn in [('distance',joint['distance_scale'],1),('gyro',1,joint['gyro_scale']),('combined',joint['distance_scale'],joint['gyro_scale']),('held_out_combined',loo[IDS.index(sid)]['distance_scale'],loo[IDS.index(sid)]['gyro_scale'])]:
            h=raw[a,2]+np.r_[0,np.cumsum(dh[a:b-1]*turn)]
            v=local[a:b]*scale
            delta=np.array([np.sum(np.cos(h)*v[:,0]-np.sin(h)*v[:,1]),np.sum(np.sin(h)*v[:,0]+np.cos(h)*v[:,1])])-(raw[b,:2]-raw[a,:2])
            angle=tr.rec[a][2]-raw[a,2]
            c,z=math.cos(angle),math.sin(angle)
            delta=np.array([c*delta[0]-z*delta[1],z*delta[0]+c*delta[1]])
            err=np.array([lc['dx_mm'],lc['dy_mm']])-delta
            outcomes[name]=dict(dx_mm=float(err[0]),dy_mm=float(err[1]),dist_mm=float(np.linalg.norm(err)),dh_deg=float(wrapd(lc['dh_deg']-np.degrees(np.sum(dh[a:b]))*(turn-1))))
        effects.append(dict(session=sid,before=lc,after=outcomes,net_turn_deg=float(np.degrees(np.sum(dh[a:b])))))
    print(json.dumps(dict(method='Robust tag-bearing scatter fit with unknown per-session tag positions; POSE SETs removed. Parameters multiply recorded distance and signed gyro increments. Pivot offset is forward,left from recorded origin to assumed stationary pivot. All uncertainty is conditional on this motion model.', replay_note='Approximate endpoint delta replay from last home fix to first return sighting, applied to reported median loop error. Does not rerun pose filtering or reproduce within-return medians. In-sample fit is not independent validation. Local segment bootstrap intervals omit systematic camera errors.', joint=joint,leave_one_session_out=loo,distance=ds,gyro=gs,distance_segments=distance,gyro_groups=gyro,pivot_fits=pivots,effects=effects),indent=2))

if __name__ == '__main__': main()
