"""Signed-distance reference generation and steering MPPI for the pushback rig."""
from math import atan, cos, degrees, exp, pi, radians, sin
from random import Random

from .planning import move, sweep
from .rtk import train_state
from .vehicle import BASE, MAIN, OFFSET

CASES = {
    "p01": "直线推出", "p02": "左转 90°", "p03": "右转 90°",
    "p04": "S 形推出", "p05": "初始偏角", "p06": "窄机位",
    "p07": "机尾横穿", "p08": "折叠保护", "p09": "往返换向", "p10": "推出转牵引",
}
STEP_M = 0.2


def initial(case):
    return train_state((100. if case == AUTO_CASE else 150., {"p02": 38., "p03": -38.}.get(case, 0.), 0.),
                       3. if case == "p05" else 0., OFFSET)


def obstacles(case):
    if case == "p06":
        return [("stairs", 116, 21, 24, 3), ("bus", 116, -21, 24, 3)]
    return []


def reference(case):
    """Prescribe aircraft heading, solve for the tug turn at each signed step."""
    lengths = {"p02": [110], "p03": [110], "p04": [88], "p05": [68],
               "p07": [40], "p08": [110], "p09": [12, 12, 8], "p10": [28, 44]}
    pose = train_state(initial(case)[:3], 0, OFFSET)
    legs = []
    for leg, length in enumerate(lengths.get(case, [32])):
        direction = 1 if leg % 2 else -1
        ds = direction * STEP_M
        path = []
        for i in range(round(length / STEP_M)):
            s = (i + .5) * STEP_M
            da = 0.
            if case in ("p02", "p03", "p08"):
                # 16 m curvature ramps leave a straight final segment.
                da = STEP_M * (pi / 2) * max(0., min(1., s/16, (102-s)/16)) / 86
                if case == "p03":
                    da = -da
            if case == "p04" and s < 80:
                da = STEP_M * .017 * sin(2*pi*s/80)
            beta = pose[2] - pose[8]
            turn = (ds * sin(beta) - MAIN * da) / (OFFSET * cos(beta)) if da or direction < 0 else 0
            delta = atan(BASE * turn / ds)
            path.append((pose, delta))
            pose = move(pose, ds, delta)
        path.append((pose, 0.))
        legs.append((direction, path))
    return legs


def main_gear(state):
    return (state[6]-MAIN*cos(state[8]), state[7]-MAIN*sin(state[8]))


def tracking(state, ref, direction):
    pose, feed = ref
    dx, dy = state[0]-pose[0], state[1]-pose[1]
    cross = dy*cos(pose[2])-dx*sin(pose[2])
    heading = state[2]-pose[2]
    beta = heading - (state[8]-pose[8])
    # Spatial LQR around the reference, with the unstable reverse hitch mode.
    correction = (.02*cross-.971*heading+1.448*beta if direction < 0
                  else -.02*cross-.427*heading-.069*beta)
    return feed + BASE*correction


class Controller:
    """Receding-horizon path integral steering with paired perturbations."""

    def __init__(self):
        self.rng = Random(506)

    def solve(self, state, path, index, direction, previous):
        horizon = min(16, (len(path)-1-index)//2)
        nominal = tracking(state, path[index], direction)
        if horizon == 0:
            return previous, []
        samples = []
        for pair in range(9):
            noise = [self.rng.gauss(0, .025) if pair else 0. for _ in range(horizon)]
            for sign in ((1, -1) if pair else (1,)):
                predicted, steer, cost, trace = state, previous, 0., []
                for j, perturbation in enumerate(noise):
                    k = index + 2*j
                    control = tracking(predicted, path[k], direction) + sign*perturbation
                    steer = max(-.32, min(.32, max(steer-.035, min(steer+.035, control))))
                    predicted = move(predicted, direction*.4, steer)
                    ref = path[k+2][0]
                    beta = predicted[2]-predicted[8]
                    if abs(beta) >= radians(32):
                        cost = float("inf")
                        break
                    x, y = main_gear(predicted)
                    rx, ry = main_gear(ref)
                    trace.append((x, y))
                    cost += ((x-rx)**2+(y-ry)**2 + 8*(predicted[2]-ref[2])**2
                             + 25*(beta-ref[2]+ref[8])**2 + 4*perturbation**2)
                samples.append((cost, sign*noise[0], trace))
        best = min(samples, key=lambda sample: sample[0])
        if best[0] == float("inf"):
            return None, []
        weights = [exp((best[0]-cost)/.18) for cost, _, _ in samples]
        residual = sum(w*s[1] for w, s in zip(weights, samples))/sum(weights)
        delta = max(previous-.022, min(previous+.022, nominal+residual))
        return max(-.32, min(.32, delta)), best[2]


def brake_risk(state, direction, speed, steer, objects, stop_angle):
    distance = speed**2 / 1.2 + .4*abs(speed) + .35
    for _ in range(6):
        nxt = move(state, direction*distance/6, steer)
        if abs(degrees(nxt[2]-nxt[8])) >= stop_angle:
            return "FOLD"
        if objects and sweep(state, nxt, objects)[0] < .5:
            return "CLEARANCE"
        state = nxt
    return None


# Opt-in physical trial. Keep the original ten regression fixtures unchanged.
AUTO_CASE = "auto_offset"
AUTO_TARGET = (100., 15., 0.)


def mission_route(case):
    """Build the signed MPPI legs and the independent acceptance pose."""
    if case != AUTO_CASE:
        legs = reference(case)
        return legs, legs[-1][1][-1][0]
    from .routing import Stand, signed_search
    state = initial(case)
    target = Stand(*AUTO_TARGET)
    steps = signed_search(state, target, obstacles(case))
    if not steps:
        raise ValueError("No feasible path before Gazebo startup")
    legs = []
    for distance, steer, nxt in steps:
        direction = 1 if distance > 0 else -1
        if not legs or direction != legs[-1][0]:
            if legs:
                legs[-1][1].append((state, 0.))
            legs.append((direction, []))
        legs[-1][1].append((state, steer))
        state = nxt
    legs[-1][1].append((state, 0.))
    return legs, train_state(AUTO_TARGET, 0., OFFSET)
