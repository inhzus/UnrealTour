"""Offline sensitivity of straight-line SU7 Ultra acceleration. Python 3, SI.

Approximate 2-axle longitudinal balance, with rigid quasi-static load transfer.
Independently compare against UE captures before interpreting sensitivities.
Does not predict terminal speed, thermal state or race pace.
"""


def run(slope, mass=2435., cda=.72, crr=.013, radius=.35, slip=.10,
        gear=.97, gearing=1., dc=1330000., mu=1.22):
    def axle(load, ratio, torque, power):
        # Axle load, summed shaft power and torque. Symmetric full-pedal run.
        grip = mu*load*(1.-.08*(load/12000.-1.))
        lo, hi = 0., min(grip, gear*ratio*torque/radius)
        for _ in range(16):
            force = (lo+hi)*.5
            tread = v*(1.+slip*force/grip)
            omega = tread*ratio/radius
            excess = max(0., omega*torque/power-1.)
            limit = min(power/(1.+slope*excess), (dc-2000.)*.928*power/1138000.)
            if force*tread > gear*limit:
                hi = force
            else:
                lo = force
        return lo

    times = {}
    x = t = v = road = 0.
    dt = .01
    while x < 400.:
        if t > 30.:
            raise ValueError("Unable to complete 400 m within the sensitivity model domain")
        down = .5*1.225*.48*v*v
        front = mass*9.81*1.45/3.+.4*down-road*.50/3.
        rear = mass*9.81+down-front
        road = (axle(front, gearing*7.5, 500., 288000.)
                + axle(rear, gearing*9.5, 1270., 850000.)
                - crr*(front+rear))
        dv = (road-.5*1.225*cda*v*v)*dt/mass
        for target in (100, 200):
            if v < target/3.6 <= v+dv:
                times[target] = t+dt*(target/3.6-v)/dv
        x += dt*(v+.5*dv)
        t += dt
        v += dv
    fraction = (x-400.)/(dt*(v-.5*dv))
    return (times[100], times[200]-times[100], t-dt*fraction, (v-dv*fraction)*3.6)


if __name__ == "__main__":
    print("scenario,0-100_s,100-200_s,400m_s,400m_kph")
    # Calibrate on the 100-200 interval alone. Times are differences of
    # published best splits and may not represent a single run.
    target = 5.82-2.36
    slopes = [n/100 for n in range(0, 31, 5)]
    fit = min(slopes, key=lambda s: abs(run(s)[1]-target))

    def show(label, **kwargs):
        print(label, *(f"{x:.3f}" for x in run(**kwargs)), sep=",")

    for slope in slopes:
        show(f"slope={slope}", slope=slope)
    for key, pair in dict(mass=(2360., 2535.), cda=(.62, .82), crr=(.01, .016),
                          slip=(.06, .14), radius=(.34, .36), gear=(.94, .99),
                          gearing=(.95, 1.05), dc=(800000., 600000.),
                          mu=(1.15, 1.3)).items():
        for value in pair:
            for slope in (0., fit):
                show(f"slope={slope} {key}={value}", slope=slope, **{key: value})
