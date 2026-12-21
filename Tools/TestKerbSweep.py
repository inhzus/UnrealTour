"""Offline C4 audit of heave/pitch/roll, separate from the Chaos replay.

Use Python 3 + numpy. Supply the 120 Hz TestUltra runway capture and a new output
folder. Numerical failures are recorded per corner and return status 1. The
four-mount model couples heave, pitch and roll, freezes horizontal velocity and
uses interpolated gameplay loads as a balanced flat-road operating point.
"""
import argparse
import csv
import itertools
import json
import math
from pathlib import Path

import numpy as np

# Pave's triangulated full-height section, not a continuous sinusoid.
CUTS = np.array([0, 15, 34, 60, 84, 103]) * .01
HEIGHTS = .022 * (1 - np.cos(2 * np.pi * CUTS / 1.03))
MASS = 2435.
SCALE = MASS / 1300.
K = 51000. * SCALE
C = 4400. * SCALE
X = np.array([1.55, 1.55, -1.45, -1.45])
Y = np.array([-.85, .85, -.85, .85])
ARMS = np.column_stack([np.ones(4), X, Y])
INERTIA = MASS * np.array([1., (2.44**2 + .33**2)/3., (.98**2 + .33**2)/3.])
STATIC = MASS * 9.81 * np.array([1.45, 1.45, 1.55, 1.55])/6.
NAMES = ['fl', 'fr', 'rl', 'rr']


def load_at_speed(path, kph):
    with path.open(newline='') as f:
        for row in csv.DictReader(f):
            v = float(row['vx_mps'])*3.6
            if v >= kph:
                assert int(row['contacts']) == 4 and float(row['throttle']) > .99
                frac = (kph - prev_v)/(v - prev_v)
                return {key: float(prev[key])*(1-frac) + float(row[key])*frac for key in row}
            prev_v, prev = v, row
    raise ValueError(f'No gameplay crossing at {kph} km/h')


def simulate(kph, operating, hz, stall_ms, *, reference=False, rigid=False, legacy=False):
    # Each batch includes the 32 distinct translations per side. At 90 degrees
    # the orientations are mirrors of the same geometry.
    cases = np.array(list(itertools.product((15, 90), (-1, 1), range(32))))
    angle, side, phase = cases.T
    v = kph/3.6
    normal = np.sin(np.deg2rad(angle))[:, None]
    cross = np.cos(np.deg2rad(angle))[:, None]*side[:, None]
    projection = X*normal + Y*cross
    vn = normal*v
    starts = (projection.max(1, keepdims=True)-projection)/vn + phase[:, None]/3840.
    ends = starts + 1.03/vn
    base = np.array([operating[n+'_load_N'] for n in NAMES])
    trim = (base-STATIC)/K
    body = np.zeros((len(cases), 3))
    rate = np.zeros_like(body)
    plus, minus, peak, loads, hits, air, peak_air, last = (np.zeros_like(starts) for _ in range(8))
    max_rays = np.zeros(len(cases), dtype=int)
    trace = []
    # Idle pre-entry time is flat and balanced. Anchor the long frame so it
    # straddles first entry for every phase. Clean ticks start at phase zero.
    t = -stall_ms/2000.
    last_t = ends.max() + .5
    first = True
    if not legacy:
        # All nominal frame/stall durations contain whole solver steps.
        # Test the outer impulse commit separately from a fine-step solve.
        # Midpoint sampling avoids the start-of-interval bias in old reference.
        step = 1./hz if reference else 1./120
        count = 1 if reference else 8
        h = step/count
        max_rays[:] = count*4
        t = -.1
        remaining = 0
        stalled = False
        while t < last_t:
            if not remaining:
                # Replay the exact packet boundaries from the Chaos fixture.
                # The numerical state persists between packets.
                if not stalled and stall_ms and t >= (-.1 if stall_ms == 200 else -4/120)-1.e-8:
                    remaining = round(stall_ms*.12)
                    stalled = True
                else:
                    remaining = 1 if reference else 120//hz
                assert 1 <= remaining <= 24
            remaining -= 1
            shadow, vel = body.copy(), rate.copy()
            acc = np.zeros_like(body)
            for j in range(count):
                vz = vel @ ARMS.T
                d = (t+(j+.5)*h-starts)*vn
                inside = (d >= 0.) & (d < 1.03)
                hits += inside & (last == 0)
                last = inside
                raw = np.interp(d,CUTS,HEIGHTS,left=0.,right=0.) + trim - shadow @ ARMS.T - vz*(.5*h)
                travel = np.clip(raw,-.12,.12)
                force = np.where(raw >= -.12, np.clip(STATIC+K*travel-C*vz,0.,14000.*SCALE),0.)
                peak = np.maximum(peak,travel)
                loads = np.maximum(loads,force)
                plus += np.maximum(force-base,0.)*h
                minus += np.minimum(force-base,0.)*h
                air = np.where(force == 0.,air+h,0.)
                peak_air = np.maximum(peak_air,air)
                if not rigid:
                    a = ((force-base) @ ARMS)/INERTIA
                    acc += a/count
                    vel += a*h
                    vel[:,1:] *= 1.-.68*h
                    shadow += vel*h
            rate += acc*step
            rate[:,1:] *= 1.-.68*step
            body += rate*step
            t += step
            trace.append((t,rate[:,0].copy()))
        assert stalled == bool(stall_ms)
    while legacy and t < last_t:
        dt = stall_ms*.001 if first and stall_ms else 1./hz
        first = False
        z = body @ ARMS.T
        vz = rate @ ARMS.T
        # Same 10 cm / 1.5 cm, 40-sample bound as FWheelStep. The fine
        # reference advances all four corners together with a single ray.
        if reference:
            count = np.ones_like(starts, dtype=int)
        else:
            count = np.minimum(np.ceil(np.maximum(v*dt/.10, abs(vz)*dt/.015)), 40).astype(int)
        max_rays = np.maximum(max_rays, count.sum(1))
        j = np.arange(count.max())[None,None,:]
        ok = j < count[:,:,None]
        offset = np.where(count[:,:,None] == 1, 0., (j+.5)*dt/count[:,:,None])
        d = (t+offset-starts[:,:,None])*vn[:,:,None]
        height = np.interp(d, CUTS, HEIGHTS, left=0., right=0.)
        inside = ok & (d >= 0) & (d < 1.03)
        hits += (inside & (last[:,:,None] == 0)).any(2)
        last = ((t+dt-starts)*vn >= 0) & (t+dt < ends) & inside.any(2)
        raw = height + (trim - z)[:,:,None] - vz[:,:,None]*offset
        travel = np.clip(raw, -.12, .12)
        force = np.clip(STATIC[None,:,None] + K*travel - C*vz[:,:,None], 0., 14000.*SCALE)
        force = np.where(ok & (raw >= -.12), force, 0.)
        peak = np.maximum(peak,np.where(ok, travel, -.12).max(2))
        loads = np.maximum(loads,force.max(2))
        excess = np.where(ok,force-base[None,:,None],0.)
        plus += np.maximum(excess,0.).sum(2)*dt/count
        minus += np.minimum(excess,0.).sum(2)*dt/count
        f = force.sum(2)/count
        air = np.where(f==0.,air+dt,0.)
        peak_air = np.maximum(peak_air,air)
        acc = ((f-base) @ ARMS)/INERTIA
        ns = min(8, math.ceil(120*dt-1.e-9))
        for _ in range(ns):
            if not rigid:
                rate += acc*(dt/ns)
                rate[:,1:] *= math.exp(-.68*dt/ns)
                body += rate*(dt/ns)
            trace.append((t+(_+1)*dt/ns, rate[:,0].copy()))
        t += dt
    return dict(cases=cases, starts=starts, ends=ends, pos=plus, neg=minus,
                peak=peak, load=loads, hits=hits, flight=peak_air, rays=max_rays,
                t=np.array([i[0] for i in trace]), vz=np.array([i[1] for i in trace]))

def audit(path, folder,legacy=False,old_model=False):
    rows = []
    reference_delta = {}
    for kph in (300, 350):
        op = load_at_speed(path,kph)
        ref = simulate(kph, op, 3840, 0, reference=True,legacy=legacy)
        rate = 3840
        while rate < 30720:
            rate *= 2
            fine = simulate(kph, op, rate, 0, reference=True,legacy=legacy)
            delta = max(float(np.max(abs(ref[key]-fine[key])/np.maximum(abs(fine[key]), 1.e-6)))
                        for key in ('pos', 'neg', 'peak'))
            if delta < .01:
                if not legacy:
                    ref = fine
                break
            ref = fine
        if delta >= .01:
            raise ArithmeticError('Reference did not converge')
        reference_delta[kph] = dict(check_hz=rate, worst_relative_change=delta)
        for hz, stall in itertools.product((30,60,120), (0,50,100,200)):
            run = simulate(kph, op, hz, stall,legacy=legacy or old_model)
            rig = simulate(kph, op, hz, stall, rigid=True,legacy=legacy or old_model)
            for i, (angle, side, j) in enumerate(run['cases']):
                vz = np.interp(run['t'],ref['t'],ref['vz'][:,i],left=0.)
                dv = float(abs(vz-run['vz'][:,i]).max())
                for wheel,n in enumerate(NAMES):
                    loc = i,wheel
                    impulse_ok = all(abs(run[k][loc]-ref[k][loc]) <= max(5., .05*abs(ref[k][loc]))
                                     for k in ('pos','neg'))
                    travel_mm = abs(run['peak'][loc]-ref['peak'][loc])*1000.
                    load_pct = abs(run['load'][loc]/ref['load'][loc]-1.)*100.
                    flight_ms = 1000*run['flight'][loc]
                    ref_flight = 1000*ref['flight'][loc]
                    detected = run['hits'][loc] == rig['hits'][loc] == 1
                    passed = detected and impulse_ok and travel_mm <= 5 and load_pct <= 10 and dv <= .1 and abs(flight_ms-ref_flight)<=1000/hz
                    rows.append(dict(kph=kph, hz=hz, angle=angle, side=side, phase=j, stall_ms=stall,
                                     wheel=n, entry_s=run['starts'][loc], exit_s=run['ends'][loc],
                                     soc=op['soc'], base_N=op[n+'_load_N'], rig_crossings=int(rig['hits'][loc]),
                                     crossings=int(run['hits'][loc]), pos_Ns=run['pos'][loc], ref_pos_Ns=ref['pos'][loc],
                                     neg_Ns=run['neg'][loc], ref_neg_Ns=ref['neg'][loc], impulse_ok=int(impulse_ok),
                                     peak_N=run['load'][loc], ref_peak_N=ref['load'][loc], load_error_pct=load_pct,
                                     peak_mm=run['peak'][loc]*1000, ref_mm=ref['peak'][loc]*1000, travel_error_mm=travel_mm,
                                     max_dvz=dv, flight_ms=flight_ms, ref_flight_ms=ref_flight,
                                     peak_rays=run['rays'][i], pass_numeric=int(passed)))
    assert len(rows)==3072*4
    folder.mkdir(parents=True,exist_ok=True)
    with (folder/'corners.csv').open('w', newline='') as out:
        writer=csv.DictWriter(out, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    result = dict(reference=reference_delta)
    for stall in (0,50,100,200):
        subset = [r for r in rows if r['stall_ms']==stall]
        def failed(test):
            return sum(any(test(r) for r in subset[i:i+4]) for i in range(0,len(subset),4))
        result[stall] = dict(cases=len(subset)//4,
            missed=failed(lambda r:r['crossings']!=1 or r['rig_crossings']!=1),
            impulse=failed(lambda r:not r['impulse_ok']),
            load=failed(lambda r:r['load_error_pct']>10),
            travel=failed(lambda r:r['travel_error_mm']>5),
            velocity=failed(lambda r:r['max_dvz']>.1),
            numeric_failures=failed(lambda r:not r['pass_numeric']),
            ray_budget_exceeded=failed(lambda r:r['peak_rays']>32),
            **{k:float(max(r[k] for r in subset)) for k in
               ('travel_error_mm','load_error_pct','max_dvz','ref_flight_ms','flight_ms','peak_rays')})
    (folder/'summary.json').write_text(json.dumps(result,indent=2))
    print(folder, json.dumps(result), flush=True)
    return any(result[s]['numeric_failures'] or result[s]['ray_budget_exceeded'] for s in (0,50,100,200))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runway',type=Path)
    parser.add_argument('out',type=Path)
    parser.add_argument('--repeat',type=int,default=1)
    parser.add_argument('--legacy',action='store_true',help='Reproduce the pre-substep audit and reference')
    parser.add_argument('--old-model',action='store_true',help='Evaluate the previous sampler against the converged midpoint reference')
    args=parser.parse_args()
    if args.repeat < 1:
        parser.error('repeat must be positive')
    failures=[audit(args.runway,args.out/f'run{k+1}',args.legacy,args.old_model) for k in range(args.repeat)]
    raise SystemExit(int(any(failures)))
