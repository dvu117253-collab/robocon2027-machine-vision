"""Ball gripping bench: BR + ball only, same solver / simulation step as the arena, many times faster than real time.
   python3 tools/grip_bench.py ROUNDS key=value ...      (prints: rounds that held through the whole cycle, offset in the hand)
keys: press (right finger target depth beyond the ball surface, m), a (arm acceleration), ab (robot acceleration), mu, dz, sub='old=>new;..' (replace strings in the URDF), v (closing speed)"""
import math, random, re, subprocess, sys, tempfile, os
import gz.sim8 as sim
from gz.math7 import Pose3d

N = int(sys.argv[1]); K = dict(q.split('=', 1) for q in sys.argv[2:])
g = lambda k, d: float(K.get(k, d)); g0 = lambda k: float(K[k])
D = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
U = subprocess.run(['xacro', D + '/src/robocon2027_robots/urdf/robot_BR_red.urdf.xacro', 'prefix:=b_', 'robot_ns:=b', 'robot_color:=red', 'sensors:=false'], capture_output=True, text=True, check=True).stdout
if 'mu' in K:
    U = re.sub(r'(reference="b_(?:left|right)_(?:disc|finger|upper)"><mu1>)[\d.]+(</mu1><mu2>)[\d.]+', lambda m: m[1] + K['mu'] + m[2] + K['mu'], U)
def num(link, F):                                   # move the collision nubs of a link: F(x, y, z) -> (x, y, z)
    global U
    i = U.index(f'<link name="b_{link}">'); j = U.index('</link>', i)
    U = U[:i] + re.sub(r'(<collision>\s*<origin [^>]*xyz=")([^"]+)("[^>]*/>\s*<geometry>\s*<sphere)', lambda m: m[1] + ' '.join(map(str, F(*map(float, m[2].split())))) + m[3], U[i:j]) + U[j:]
if 'r' in K:                                        # scale factor of the radius of the 3-nub cradle on the left finger
    num('left_disc', lambda x, y, z: (x * g0('r'), y, 0.0024 + (z - 0.0024) * g0('r')))
if 'rp' in K:                                       # right finger: 3 nubs (opposite direction) instead of 1, radius rp (m)
    q = g0('rp'); i = U.index('<link name="b_right_disc">'); j = U.index('</link>', i)
    num('right_disc', lambda x, y, z: (0, y, 0.0024 - q))
    j = U.index('</link>', U.index('<link name="b_right_disc">'))
    U = U[:j] + ''.join(f'<collision><origin xyz="{x} -0.012 {z}"/><geometry><sphere radius="0.012"/></geometry></collision>' for x, z in ((.866 * q, .0024 + q / 2), (-.866 * q, .0024 + q / 2))) + U[j:]
if 'luc' in K:                                       # maximum clamping force of the right finger (N)
    i = U.index('<joint name="b_right_finger_joint"'); j = U.index('</joint>', i); U = U[:i] + re.sub(r'effort="[\d.]+"', f'effort="{K["luc"]}"', U[i:j]) + U[j:]
if K.get('them'):                                   # extra nubs: finger:x:y:z (y measured outward from the nub surface), comma separated
    for q in K['them'].split(','):
        side, x, y, z = q.split(':'); s = 1 if side.startswith('left') else -1
        c = f'<collision><origin xyz="{x} {s * (0.012 + float(y))} {z}"/><geometry><sphere radius="0.012"/></geometry></collision>'
        n = U.count(f'<link name="b_{side}">'); assert n == 1, (side, n)
        i = U.index(f'<link name="b_{side}">'); j = U.index('</link>', i); U = U[:j] + c + U[j:]
f = tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False); f.write(U); f.close()
S = subprocess.run(['gz', 'sdf', '-p', f.name], capture_output=True, text=True, check=True).stdout; os.unlink(f.name)
S = re.sub(r"<plugin .*?</plugin>", '', S, flags=re.S); S = re.sub(r'<plugin [^>]*/>', '', S)
ROB = S[S.index('<model'):S.rindex('</sdf>')]
F0, R, WY, AX, RO = 0.15, 0.06, 0.265, (0.285, 0.095, -0.095, -0.285), (-1, -1, 1, 1)
RB = 0.099


def world(dx, dy, dz):
    z = 0.21 + 0.18 + dz                            # disc centre when lift = 0.18
    return f'''<sdf version="1.10"><world name="w"><gravity>0 0 -9.81</gravity>
<physics name="p" type="ode"><max_step_size>0.01</max_step_size><real_time_factor>0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<model name="g"><static>true</static><link name="l"><collision name="c"><geometry><box><size>40 40 1</size></box></geometry></collision><pose>0 0 -0.5 0 0 0</pose></link></model>
{ROB}
<model name="ped"><pose>{0.75 + dx} {dy} 0 0 0 0</pose><link name="l"><pose>0 0 {z - 0.105 - 0.01} 0 0 0</pose><inertial><mass>1</mass></inertial>
<collision name="c"><pose>0 0 0 0 0 0</pose><geometry><cylinder><radius>0.03</radius><length>0.02</length></cylinder></geometry></collision></link>
<joint name="j" type="prismatic"><parent>world</parent><child>l</child><axis><xyz>0 0 1</xyz><limit><lower>-1</lower><upper>1</upper><effort>1000</effort></limit></axis></joint></model>
<model name="ball"><pose>{0.75 + dx} {dy} {z + 0.001} 0 0 0</pose><link name="cube"><inertial><mass>0.27</mass><inertia><ixx>0.01225</ixx><iyy>0.01225</iyy><izz>0.01225</izz></inertia></inertial>
<collision name="c"><geometry><sphere><radius>0.105</radius></sphere></geometry><surface><friction><ode><mu>10.1</mu><mu2>10.1</mu2></ode></friction></surface></collision></link></model>
</world></sdf>'''


class Ax:
    def __init__(s, p): s.p = s.g = p; s.v = 0.0
    def step(s, a, vm):
        e = s.g - s.p
        if abs(e) < 2e-4 and abs(s.v) < a * .015: s.p, s.v = s.g, 0.0; return
        vd = math.copysign(min(vm, math.sqrt(1.7 * a * abs(e)), abs(e) / .01), e)
        s.v += max(-a * .01, min(a * .01, vd - s.v)); s.p += s.v * .01


def trial(seed):
    rnd = random.Random(seed); u = lambda w: rnd.uniform(-w, w)
    dz = -g('dz', 0) + u(g('lech', 0.006))
    t = tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False); t.write(world(u(g('lech', 0.008)), u(0.006), dz)); t.close()
    fx = sim.TestFixture(t.name); st = {'n': 0, 'drop': None, 'max': 0.0, 'off': None, 'J': None, 'log': []}
    L, Sl = Ax(0.18), Ax(0.65); gl, gr = [0.16], [0.16]; bv, bw = [0.0, 0.0], [0.0]
    a, ab, vc = g('a', 4), g('ab', 3), g('v', 0.06)
    # realistic scenario: grip 1.2 s, remove the support, raise 3 cm, retract the arm while driving sideways + turning 180 degrees, raise high, extend, brake
    def cfg(ecm):
        M = sim.Model(sim.World(sim.world_entity(ecm)).model_by_name(ecm, 'robot_BR_red') or 0) if 0 else None
        W = sim.World(sim.world_entity(ecm)); names = re.findall(r"<model name=['\"]([^'\"]+)['\"]", ROB)
        M = sim.Model(W.model_by_name(ecm, names[0])); P = sim.Model(W.model_by_name(ecm, 'ped')); B = sim.Model(W.model_by_name(ecm, 'ball'))
        J = {k: sim.Joint(M.joint_by_name(ecm, 'b_' + k)) for k in ['lift_joint', 'slide_joint', 'left_finger_joint', 'right_finger_joint', 'right_upper_joint', 'left_disc_joint', 'right_disc_joint',
             *[f'leg{i}_joint' for i in (1, 2, 3, 4)]]}
        for q in J.values(): q.enable_position_check(ecm, True)
        jn = re.findall(r"<joint name=['\"]b_([^'\"]*)['\"]", ROB)
        J['w'] = [(sim.Joint(M.joint_by_name(ecm, 'b_' + n)), n) for n in jn if 'wheel' in n]
        J['p'] = sim.Joint(P.joint_by_name(ecm, 'j')); J['disc'] = sim.Link(M.link_by_name(ecm, 'b_left_finger')); J['ball'] = sim.Link(B.link_by_name(ecm, 'cube')); J['body'] = sim.Link(M.link_by_name(ecm, 'b_base_link'))
        J['disc'].enable_velocity_checks(ecm, True); J['ball'].enable_velocity_checks(ecm, True)
        st['J'] = J
    def hb0(c):
        return 0.075 * (1 - math.cos(2 * math.pi * (c - 1.2) / g('bac', 0.8))) if 'bac' in K and 1.2 <= c < 3.6 else 0.0
    def pre(info, ecm):
        J = st['J']
        if J is None or info.paused: return
        n = st['n'] = st['n'] + 1; T = n * .01
        def go(k, target, vm):
            p = J[k].position(ecm); p = p[0] if p else 0.0
            J[k].set_velocity(ecm, [max(-vm, min(vm, (target - p) / .01))]); return p
        if T > 0.6: Sl.g = 0.65
        if 0.6 < T: gl[0] = max(RB - .001, gl[0] - vc * .01 * (4 if gl[0] > RB + .012 else 1))
        close = 0.6 + (0.16 - RB) / (vc * 2) + .25
        if T > close: gr[0] = max(RB + 0.0060 - g('press', 0.0025) if T > close + .7 else RB - .004, gr[0] - vc * .01 * (4 if gr[0] > RB + .012 else 1))
        go2 = T - close - 1.3
        J['p'].set_velocity(ecm, [-0.3 if go2 > -.3 and go2 < .7 else 0.0])
        tgt = (0.0, 0.0, 0.0)
        c = go2 % 7.0 if go2 > .3 else -1
        if c >= 0:
            if c < .8: L.g = .21; Sl.g = .06 if c > .05 else Sl.g
            if .35 < c < 1.7: tgt = (0.15, 0.9, 2.6)
            elif 1.7 <= c < 3.2: tgt = (1.8, 0, 0)
            if c > 2.4: L.g = .72
            if c > 3.4: Sl.g = .61
            if 5 < c < 5.8: tgt = (-1.2, 0, 0)
            if c > 6: Sl.g = .3
        for i in (0, 1): bv[i] += max(-ab * .01, min(ab * .01, tgt[i] - bv[i]))
        bw[0] += max(-.12, min(.12, tgt[2] - bw[0]))
        L.step(a if L.g > L.p else .75 * a, g('vz', 1.0)); Sl.step(a, min(.8 if c > 3.4 else 2.0, g('vs', 2.0)))
        if rnd.random() >= g('rung', 0):                # jitter: fraction of ticks whose command arrives late (the arm stops one tick, then jerks to catch up)
            st['q'] = (L.p, Sl.p, hb0(c))
        qL, qS, qh = st.get('q', (L.p, Sl.p, 0.0))
        go('lift_joint', qL, 2.0); go('slide_joint', qS, 2.0)
        fl = go('left_finger_joint', gl[0] - F0, g('vf', .6)); fr = go('right_finger_joint', gr[0] - F0, g('vf', .6)); go('right_upper_joint', .119 - F0, .6)
        go('left_disc_joint', 0, 8); go('right_disc_joint', 0, 8)
        for i in (1, 2, 3, 4):                          # climbing a step: the body bobs 15 cm up and down with the step acceleration
            go(f'leg{i}_joint', qh, 2.0)
        for q, nme in J['w']:
            i = int(re.search(r'(\d)', nme)[1]) - 1; left = re.search(r'wheel_l', nme) is not None
            y, sg = (WY, RO[i]) if left else (-WY, -RO[i])
            q.set_velocity(ecm, [(bv[0] - bw[0] * y + sg * (bv[1] + bw[0] * AX[i])) / R])
        d, b = J['disc'].world_pose(ecm), J['ball'].world_pose(ecm)
        if d and b and T > close + .8:
            r = d.rot().rotate_vector_reverse(b.pos() - d.pos()); o = (1000 * r.x(), 1000 * (r.y() + fl + F0), 1000 * r.z())
            st['off'] = o
            if 'xem' in K and n % 10 == 0: st['log'].append('%.1f:%+.0f/%+.0f/%+.0f f%.3f' % (go2, *o, fr + F0))
            if go2 > .3:
                if go2 < 6.9: st['max'] = max(st['max'], math.hypot(o[0], o[2]))
                if st['drop'] is None and math.hypot(o[0], o[2]) > 75: st['drop'] = round(go2, 2)
    fx.on_configure(lambda e, sdf, ecm, ev: cfg(ecm)) if 0 else fx.on_pre_update(lambda i, ecm: (st['J'] is None and cfg(ecm), pre(i, ecm))); fx.finalize()
    for _ in range(12):
        fx.server().run(True, 200, False)
        if st['drop']: break
    os.unlink(t.name)
    if 'xem' in K: print('\n'.join(st['log'][:: int(K['xem'])]))
    return st
r = [trial(100 + i) for i in range(int(K.get('hat', 0)), int(K.get('hat', 0)) + N)]
ok = sum(q['drop'] is None for q in r)
print(f"{' '.join(sys.argv[2:]) or 'default'}: held {ok}/{N}, survived the first cycle {sum(q['drop'] is None or q['drop'] > 7 for q in r)}/{N} | dropped at {sorted(q['drop'] for q in r if q['drop'])} | max drift in first cycle mm {[round(q['max']) for q in r if not q['drop']]}")
