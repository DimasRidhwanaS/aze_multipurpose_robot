#!/usr/bin/env python3
"""Build a MuJoCo model (MJCF) of an Aze robot from its URDF, with the leg loops closed.

The URDF (from xacro ... sim:=mujoco) is the single source of truth: links, joints,
masses, meshes and colours are copied over. MuJoCo then adds what URDF can't say:

  - a floating base (free joint), so the robot can fall over, drive and jump
  - leg loop closure: each front shin's end is pinned to the wheel axle
    (an equality "connect" constraint), so the leg is a real five-bar
  - motors, two cases:
      * the URDF has a <ros2_control> block (sim:=mujoco): one MuJoCo actuator per commanded
        joint, named exactly like the joint, as mujoco_ros2_control needs it:
        position command -> <position> (the motor driver's PD), effort -> <motor>
      * no <ros2_control> (plain viewer): hips unpowered (torque sliders, legs fold);
        --hold-legs makes them hold the standing pose
  - an IMU (site 'imu_sensor' on imu_link + quat/gyro/accel sensors)
  - a floor, light and camera

Two ways to run it:

  File mode (no ROS needed, only the ament index for package:// meshes):
      mujoco_model.py --urdf robot.urdf --out robot.xml

  ROS mode: read /robot_description, write the model, optionally open the viewer:
      ros2 run aze_core_simulator mujoco_model.py --out ~/.ros/aze_core_simulator/robot.xml --view
"""
import argparse
import math
import os
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

# ------------------------------------------------------------------ settings
TIMESTEP = 0.001          # s, 1 kHz physics (balance loop rate on the ESP32 is ~500 Hz-1 kHz)
DROP = 0.002              # m, start this far above the floor
STAND_LIFT = 0.15         # m, --test-stand: body fixed this high, so the wheels hang free
HIP_KP = 40.0             # N m / rad, --hold-legs position actuators (placeholder until ros2_control, step 9c)
HIP_KV = 0.6              # N m s / rad
HIP_DAMPING = 0.0         # N m s / rad on the hip joints: the motor's own speed limit (back-EMF)
# The floating base joint name mujoco_ros2_control looks for (odom_free_joint_name default).
FREE_JOINT = 'floating_base_joint'
IMU_LINK, IMU_SITE = 'imu_link', 'imu_sensor'
# Loop closure: front-shin tip (in the front shin frame) meets the wheel axle.
# Must match L2 in robot_wheel_biped.leg.xacro.
SHIN_TIP = (0.150, 0.0, 0.0)
# Loop stiffness: MuJoCo constraints are slightly soft. solref time constant (s) >= 2 x TIMESTEP;
# smaller = stiffer. solimp near 1 = less give.
LOOP_SOLREF = '0.002 1'
LOOP_SOLIMP = '0.95 0.99 0.001'

# Collision groups: robot geoms touch the floor but not each other.
FLOOR_CONTYPE, FLOOR_CONAFF = 1, 1
DROP_CONTYPE, DROP_CONAFF = 1, 3     # droppable objects: hit the floor, the robot and each other
DROP_SIZE = 0.12                     # m, pyramid base edge (height 0.10) / box edge
DROP_MASS = 0.15                     # kg, default
DROP_PARK = (-3.0, -2.0)             # m, where they wait on the floor (in a row along +y)
ROBOT_CONTYPE, ROBOT_CONAFF = 2, 1


# ------------------------------------------------------------------ helpers
def fmt(v):
    return ' '.join(f'{x:.6g}' for x in v)


def vec(s, n=3, default=0.0):
    return [float(x) for x in s.split()] if s else [default] * n


def rpy_to_quat(r, p, y):
    """URDF rpy (fixed X-Y-Z) to MuJoCo quaternion (w x y z)."""
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return [cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy]


def origin(el):
    o = el.find('origin') if el is not None else None
    xyz = vec(o.get('xyz')) if o is not None else [0, 0, 0]
    rpy = vec(o.get('rpy')) if o is not None else [0, 0, 0]
    return xyz, rpy_to_quat(*rpy)


def set_pose(el, xyz, quat):
    if any(abs(v) > 1e-12 for v in xyz):
        el.set('pos', fmt(xyz))
    if any(abs(a - b) > 1e-12 for a, b in zip(quat, (1, 0, 0, 0))):
        el.set('quat', fmt(quat))


def resolve_mesh(uri):
    if uri.startswith('package://'):
        from ament_index_python.packages import get_package_share_directory
        pkg, rel = uri[len('package://'):].split('/', 1)
        return os.path.join(get_package_share_directory(pkg), rel)
    if uri.startswith('file://'):
        return uri[len('file://'):]
    return uri


# ------------------------------------------------------------------ converter
def urdf_to_mjcf(urdf_xml, model_name=None, hold_legs=False, test_stand=False, drop_objects=0,
                 hip_kp=HIP_KP, hip_kv=HIP_KV, drop_shape='pyramid', drop_mass=DROP_MASS,
                 hip_damping=HIP_DAMPING):
    robot = ET.fromstring(urdf_xml)
    name = model_name or robot.get('name', 'robot')

    colours = {m.get('name'): m.find('color').get('rgba')
               for m in robot.findall('material') if m.find('color') is not None}
    links = {l.get('name'): l for l in robot.findall('link')}
    joints = robot.findall('joint')
    children = {}
    child_set = set()
    for j in joints:
        children.setdefault(j.find('parent').get('link'), []).append(j)
        child_set.add(j.find('child').get('link'))
    roots = [l for l in links if l not in child_set]
    if len(roots) != 1:
        raise ValueError(f'URDF must have one root link, found {roots}')
    root = roots[0]

    mj = ET.Element('mujoco', model=name)
    ET.SubElement(mj, 'compiler', angle='radian', inertiafromgeom='false', autolimits='true')
    ET.SubElement(mj, 'option', timestep=str(TIMESTEP), integrator='implicitfast')
    vis = ET.SubElement(mj, 'visual')
    ET.SubElement(vis, 'global', offwidth='1280', offheight='720')
    ET.SubElement(vis, 'headlight', ambient='0.4 0.4 0.4', diffuse='0.6 0.6 0.6')
    default = ET.SubElement(mj, 'default')
    ET.SubElement(ET.SubElement(default, 'default', **{'class': 'visual'}), 'geom',
                  contype='0', conaffinity='0', group='1', density='0')
    ET.SubElement(ET.SubElement(default, 'default', **{'class': 'collision'}), 'geom',
                  contype=str(ROBOT_CONTYPE), conaffinity=str(ROBOT_CONAFF), group='3',
                  density='0', rgba='0.9 0.3 0.3 0.4', friction='1.0 0.005 0.0001')
    asset = ET.SubElement(mj, 'asset')
    ET.SubElement(asset, 'texture', name='grid', type='2d', builtin='checker',
                  rgb1='0.55 0.55 0.55', rgb2='0.5 0.5 0.5', width='512', height='512')
    ET.SubElement(asset, 'material', name='floor', texture='grid', texrepeat='8 8', reflectance='0.05')
    ET.SubElement(asset, 'texture', name='sky', type='skybox', builtin='gradient',
                  rgb1='0.75 0.80 0.85', rgb2='0.45 0.50 0.55', width='256', height='256')

    world = ET.SubElement(mj, 'worldbody')
    ET.SubElement(world, 'light', pos='0 0 3', dir='0 0 -1', directional='true', diffuse='0.7 0.7 0.7')
    ET.SubElement(world, 'geom', name='floor', type='plane', size='10 10 0.05', material='floor',
                  contype=str(FLOOR_CONTYPE), conaffinity=str(FLOOR_CONAFF))
    ET.SubElement(world, 'camera', name='side', pos='0 -1.2 0.35', xyaxes='1 0 0 0 0.2 1', mode='targetbody',
                  target=root)

    # droppable pyramids (--drop-objects N): parked on the floor, drop_objects.py lifts one
    # above the robot and lets it fall, to disturb the balance
    if drop_objects and drop_shape == 'pyramid':
        a, h = DROP_SIZE / 2, 0.10
        ET.SubElement(asset, 'mesh', name='pyramid',
                      vertex=f'{-a} {-a} 0  {a} {-a} 0  {a} {a} 0  {-a} {a} 0  0 0 {h}')
    for i in range(drop_objects):
        body = ET.SubElement(world, 'body', name=f'drop_{i}',
                             pos=f'{DROP_PARK[0]} {DROP_PARK[1] + 0.4 * i} 0.001')
        ET.SubElement(body, 'freejoint', name=f'drop_{i}_joint')
        # inertia is given explicitly in this model (from the URDF), not computed from geoms
        if drop_shape == 'box':
            I = drop_mass * DROP_SIZE ** 2 / 6
            ET.SubElement(body, 'inertial', pos=f'0 0 {DROP_SIZE / 2}', mass=str(drop_mass), diaginertia=f'{I} {I} {I}')
            shape = dict(type='box', size=f'{DROP_SIZE / 2} {DROP_SIZE / 2} {DROP_SIZE / 2}', pos=f'0 0 {DROP_SIZE / 2}')
        else:
            I = drop_mass * DROP_SIZE ** 2 / 10
            ET.SubElement(body, 'inertial', pos='0 0 0.025', mass=str(drop_mass), diaginertia=f'{I} {I} {I}')
            shape = dict(type='mesh', mesh='pyramid')
        ET.SubElement(body, 'geom', **shape, rgba='0.95 0.55 0.1 1',
                      contype=str(DROP_CONTYPE), conaffinity=str(DROP_CONAFF), friction='0.8 0.005 0.0001')

    meshes = {}

    def add_geom(body, g, cls, link_name, i):
        geo = g.find('geometry')
        shape = geo[0]
        xyz, quat = origin(g)
        attrs = {'class': cls}
        if shape.tag == 'box':
            attrs.update(type='box', size=fmt([v / 2 for v in vec(shape.get('size'))]))
        elif shape.tag == 'cylinder':
            attrs.update(type='cylinder', size=fmt([float(shape.get('radius')), float(shape.get('length')) / 2]))
        elif shape.tag == 'sphere':
            attrs.update(type='sphere', size=shape.get('radius'))
        elif shape.tag == 'mesh':
            path = resolve_mesh(shape.get('filename'))
            scale = shape.get('scale')
            key = (path, scale)
            if key not in meshes:
                mname = os.path.splitext(os.path.basename(path))[0] + (f'_{len(meshes)}' if scale else '')
                meshes[key] = mname
                m = ET.SubElement(asset, 'mesh', name=mname, file=path)
                if scale:
                    m.set('scale', scale)
            attrs.update(type='mesh', mesh=meshes[key])
        else:
            return
        if cls == 'visual':
            mat = g.find('material')
            if mat is not None:
                rgba = mat.find('color').get('rgba') if mat.find('color') is not None else colours.get(mat.get('name'))
                if rgba:
                    attrs['rgba'] = rgba
        else:
            attrs['name'] = f'{link_name}_collision{"" if i == 0 else i}'
        el = ET.SubElement(body, 'geom', **attrs)
        set_pose(el, xyz, quat)

    def fill_body(body, link_name):
        link = links[link_name]
        inert = link.find('inertial')
        if inert is not None:
            xyz, quat = origin(inert)
            I = inert.find('inertia')
            g = lambda k: float(I.get(k, 0))
            el = ET.SubElement(body, 'inertial', pos=fmt(xyz), mass=inert.find('mass').get('value'),
                               fullinertia=fmt([g('ixx'), g('iyy'), g('izz'), g('ixy'), g('ixz'), g('iyz')]))
            set_pose(el, [0, 0, 0], quat)   # pos is required on <inertial>, set above
        if link_name.endswith(IMU_LINK):
            ET.SubElement(body, 'site', name=link_name[:-len(IMU_LINK)] + IMU_SITE, size='0.006',
                          rgba='1 0.5 0 1', group='4')
        for i, v in enumerate(link.findall('visual')):
            add_geom(body, v, 'visual', link_name, i)
        for i, c in enumerate(link.findall('collision')):
            add_geom(body, c, 'collision', link_name, i)
        for j in children.get(link_name, []):
            child = j.find('child').get('link')
            xyz, quat = origin(j)
            cb = ET.SubElement(body, 'body', name=child)
            set_pose(cb, xyz, quat)
            jt = j.get('type')
            if jt in ('revolute', 'continuous'):
                ja = {'name': j.get('name'), 'type': 'hinge',
                      'axis': fmt(vec(j.find('axis').get('xyz') if j.find('axis') is not None else '1 0 0'))}
                lim = j.find('limit')
                if jt == 'revolute' and lim is not None:
                    ja['range'] = f"{float(lim.get('lower', 0)):.6g} {float(lim.get('upper', 0)):.6g}"
                dyn = j.find('dynamics')
                if dyn is not None and dyn.get('damping'):
                    ja['damping'] = dyn.get('damping')
                if hip_damping > 0 and 'hip' in j.get('name'):
                    # a motor can't beat its own back-EMF: torque falls to 0 at its top speed,
                    # roughly a drag of stall torque / free speed
                    ja['damping'] = f'{hip_damping:g}'
                ja['armature'] = '0.0001'
                ET.SubElement(cb, 'joint', **ja)
            elif jt == 'prismatic':
                ET.SubElement(cb, 'joint', name=j.get('name'), type='slide',
                              axis=fmt(vec(j.find('axis').get('xyz'))))
            elif jt != 'fixed':
                raise ValueError(f"joint type '{jt}' not supported ({j.get('name')})")
            fill_body(cb, child)

    # The URDF root (base_footprint) sits on the floor; the floating body starts there.
    # test_stand: no free joint, the body is bolted in the air (bench test of the legs)
    base = ET.SubElement(world, 'body', name=root, pos=fmt([0, 0, STAND_LIFT if test_stand else DROP]))
    if not test_stand:
        ET.SubElement(base, 'freejoint', name=FREE_JOINT)
    ET.SubElement(base, 'site', name=f'{root}_site', size='0.005')
    fill_body(base, root)

    # Leg loop closure: every <side>_front_shin is pinned to its <side>_rear_shin at the wheel axle.
    equality = ET.SubElement(mj, 'equality')
    loops = 0
    for link_name in links:
        if link_name.endswith('front_shin'):
            rear = link_name[:-len('front_shin')] + 'rear_shin'
            if rear in links:
                ET.SubElement(equality, 'connect', name=link_name[:-len('front_shin')] + 'leg_loop',
                              body1=link_name, body2=rear, anchor=fmt(SHIN_TIP),
                              solref=LOOP_SOLREF, solimp=LOOP_SOLIMP)
                loops += 1

    # Hip motors. Default: unpowered, i.e. torque inputs starting at 0 (limp), limited to the
    # motor's rated effort; the viewer's sliders push on the legs in N m.
    # hold_legs: position actuators holding the standing pose (all joints at 0).
    # ros2_control takes over the motors in step 9c.
    act = ET.SubElement(mj, 'actuator')
    joint_el = {j.get('name'): j for j in joints}
    rc = robot.find('ros2_control')
    for jc in (rc.findall('joint') if rc is not None else []):
        jn = jc.get('name')
        cmds = [c.get('name') for c in jc.findall('command_interface')]
        if not cmds:
            continue                                   # state only (knees)
        lim = joint_el[jn].find('limit')
        effort = float(lim.get('effort', 0)) if lim is not None and lim.get('effort') else 0
        rng = f'{-effort:g} {effort:g}' if effort else '-100 100'
        if cmds == ['position']:
            ET.SubElement(act, 'position', name=jn, joint=jn, kp=str(hip_kp), kv=str(hip_kv), forcerange=rng)
        elif cmds == ['velocity']:
            ET.SubElement(act, 'velocity', name=jn, joint=jn, kv='1.0', forcerange=rng)
        elif cmds == ['effort']:
            ET.SubElement(act, 'motor', name=jn, joint=jn, gear='1', ctrlrange=rng)
        else:
            raise ValueError(f'{jn}: command interfaces {cmds} not supported')
    for j in (joints if rc is None else []):
        jn = j.get('name')
        if jn.endswith('hip_joint') and j.get('type') == 'revolute':
            lim = j.find('limit')
            effort = float(lim.get('effort', 0)) if lim is not None else 0
            rng = f'{-effort:g} {effort:g}' if effort else '-100 100'
            if hold_legs:
                ET.SubElement(act, 'position', name=jn.replace('_joint', '_motor'), joint=jn,
                              kp=str(HIP_KP), kv=str(HIP_KV), forcerange=rng)
            else:
                ET.SubElement(act, 'motor', name=jn.replace('_joint', '_motor'), joint=jn,
                              gear='1', ctrlrange=rng)

    # IMU: names follow mujoco_ros2_control (<sensor>_quat, _gyro, _accel)
    imu_sites = [l[:-len(IMU_LINK)] + IMU_SITE for l in links if l.endswith(IMU_LINK)]
    if imu_sites:
        sens = ET.SubElement(mj, 'sensor')
        for site in imu_sites:
            ET.SubElement(sens, 'framequat', name=f'{site}_quat', objtype='site', objname=site)
            ET.SubElement(sens, 'gyro', name=f'{site}_gyro', site=site)
            ET.SubElement(sens, 'accelerometer', name=f'{site}_accel', site=site)

    ET.indent(mj, space='  ')
    header = ('<!-- Generated by aze_core_simulator mujoco_model.py from the robot URDF. Do not edit:\n'
              f'     change the xacro instead. Leg loops closed: {loops}. -->\n')
    return header + ET.tostring(mj, encoding='unicode') + '\n', loops


# ------------------------------------------------------------------ viewer
def open_viewer(path):
    """MuJoCo's 'simulate' app from mujoco_vendor if installed, else the Python viewer."""
    candidates = []
    try:
        from ament_index_python.packages import get_package_prefix
        prefix = get_package_prefix('mujoco_vendor')
        candidates += [os.path.join(prefix, 'opt', 'mujoco_vendor', 'bin', 'simulate'),
                       os.path.join(prefix, 'bin', 'simulate')]
    except Exception:
        pass
    for c in candidates + [shutil.which('simulate') or '']:
        if c and os.access(c, os.X_OK):
            return subprocess.call([c, path])
    try:
        import mujoco  # noqa: F401
    except ImportError:
        sys.exit('No MuJoCo viewer found: run install_dependencies.sh (installs mujoco_vendor).')
    return subprocess.call([sys.executable, '-m', 'mujoco.viewer', f'--mjcf={path}'])


# ------------------------------------------------------------------ main
def read_robot_description(timeout=30.0):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('mujoco_model')
    got = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, 'robot_description', lambda m: got.setdefault('xml', m.data), qos)
    node.get_logger().info('waiting for /robot_description ...')
    end = node.get_clock().now().nanoseconds + timeout * 1e9
    while 'xml' not in got and node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if 'xml' not in got:
        sys.exit('no /robot_description received: is robot_state_publisher running?')
    return got['xml']


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--urdf', help='URDF file (default: read /robot_description)')
    ap.add_argument('--out', default=os.path.expanduser('~/.ros/aze_core_simulator/mujoco/robot.xml'))
    ap.add_argument('--name', help='model name (default: the URDF robot name)')
    ap.add_argument('--view', action='store_true', help='open the MuJoCo viewer afterwards')
    ap.add_argument('--test-stand', action='store_true',
                    help='body fixed in the air, wheels free (bench test of the legs)')
    ap.add_argument('--drop-shape', choices=['pyramid', 'box'], default='pyramid', help='droppable object shape')
    ap.add_argument('--drop-mass', type=float, default=DROP_MASS, help='kg per droppable object')
    ap.add_argument('--hip-kp', type=float, default=HIP_KP,
                    help='hip motor stiffness, N m/rad (the leg spring)')
    ap.add_argument('--hip-kv', type=float, default=HIP_KV,
                    help='hip motor damping, N m s/rad (the leg damper)')
    ap.add_argument('--hip-damping', type=float, default=HIP_DAMPING,
                    help='hip motor drag, N m s/rad: stall torque / top speed (the real motor\'s speed limit)')
    ap.add_argument('--drop-objects', type=int, default=0,
                    help='add N droppable pyramids (for drop_objects.py)')
    ap.add_argument('--hold-legs', action='store_true',
                    help='hip motors hold the standing pose (default: unpowered, the legs fold)')
    args, _ = ap.parse_known_args()   # ignore the --ros-args launch adds

    urdf = open(args.urdf).read() if args.urdf else read_robot_description()
    xml, loops = urdf_to_mjcf(urdf, args.name, hold_legs=args.hold_legs, test_stand=args.test_stand,
                             drop_objects=args.drop_objects, hip_kp=args.hip_kp, hip_kv=args.hip_kv, hip_damping=args.hip_damping,
                             drop_shape=args.drop_shape, drop_mass=args.drop_mass)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as f:
        f.write(xml)
    motors = ('ros2_control' if '<ros2_control' in urdf else
              'holding the standing pose' if args.hold_legs else 'unpowered')
    print(f'wrote {args.out} ({loops} leg loops closed, motors: {motors})', flush=True)
    if args.view:
        sys.exit(open_viewer(args.out))


if __name__ == '__main__':
    main()
