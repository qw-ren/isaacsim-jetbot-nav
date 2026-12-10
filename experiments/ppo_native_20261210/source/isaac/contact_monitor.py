"""PhysX contact evidence, independent of actor observations and safety rays.

The native callback never raises. Ground support is explicitly classified, not
counted as an obstacle collision. Missing callback evidence remains unknown.
"""
import json
import math
import traceback


def under(path, root):
    return path == root or path.startswith(root+'/')


def vector(value):
    result = [float(value[i]) for i in range(3)]
    if not all(math.isfinite(x) for x in result):
        raise ValueError('Nonfinite contact vector')
    return result


def ground_support(other_path, points):
    # Warehouse floor is at z=0. Never exempt controlled/random obstacles.
    return (not under(other_path, '/World/RandomObjects') and bool(points)
            and all(abs(p['position'][2]) <= .035 and abs(p['normal'][2]) >= .95
                    for p in points))


class ContactMonitor:
    ROBOT = '/World/jetbot'
    PROBE = '/World/ContactMonitorProbe'

    def __init__(self, stage, output, clock):
        from pxr import Usd, UsdGeom, UsdPhysics, PhysxSchema, PhysicsSchemaTools, Gf
        from omni.physx import get_physx_simulation_interface
        self.clock = clock
        self.origin = None
        self.error = None
        self.armed = False
        self.arm_callback_count = 0
        self.callbacks = self.robot_headers = self.support_headers = 0
        self.task_support_headers = 0
        self.probe_contact = False
        self.first_probe_contact = self.first_support_contact = None
        self.collisions = []
        self.startup_collisions = []
        self.support_colliders = set()
        self.resolve = lambda value: str(PhysicsSchemaTools.intToSdfPath(value))
        self.stream_path = output/'contacts.jsonl'
        suffix = 1
        while self.stream_path.exists():
            self.stream_path = output/f'contacts_resume_{suffix:02d}.jsonl'
            suffix += 1
        self.stream = self.stream_path.open('w', encoding='utf-8')
        self.body_paths = []
        robot = stage.GetPrimAtPath(self.ROBOT)
        for prim in Usd.PrimRange(robot):
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.)
                self.body_paths.append(str(prim.GetPath()))
        if len(self.body_paths) < 3:
            raise RuntimeError('Contact reporting expected on chassis and wheel rigid bodies')
        # A separate sphere falls onto a cube far outside scanner range. This
        # is a positive control, not one of the 30 navigation tasks.
        cube = UsdGeom.Cube.Define(stage, self.PROBE+'/Block')
        cube.CreateSizeAttr().Set(.5)
        UsdGeom.Xformable(cube).AddTranslateOp().Set(Gf.Vec3d(100., 100., .25))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        sphere = UsdGeom.Sphere.Define(stage, self.PROBE+'/Ball')
        sphere.CreateRadiusAttr().Set(.10)
        UsdGeom.Xformable(sphere).AddTranslateOp().Set(Gf.Vec3d(100., 100., 1.))
        UsdPhysics.CollisionAPI.Apply(sphere.GetPrim())
        UsdPhysics.RigidBodyAPI.Apply(sphere.GetPrim())
        UsdPhysics.MassAPI.Apply(sphere.GetPrim()).CreateMassAttr().Set(1.)
        PhysxSchema.PhysxContactReportAPI.Apply(sphere.GetPrim()).CreateThresholdAttr().Set(0.)
        self.subscription = get_physx_simulation_interface().subscribe_contact_report_events(self.on_contacts)

    def log(self, record):
        self.stream.write(json.dumps(record, ensure_ascii=False)+'\n')
        self.stream.flush()

    def on_contacts(self, headers, data):
        try:
            self.callbacks += 1
            stamp = self.clock.seconds
            for header in headers:
                count = int(header.num_contact_data)
                if count <= 0:  # e.g. CONTACT_LOST; not a new contact
                    continue
                actors = [self.resolve(header.actor0), self.resolve(header.actor1)]
                colliders = [self.resolve(header.collider0), self.resolve(header.collider1)]
                robot = [under(actors[i], self.ROBOT) or under(colliders[i], self.ROBOT) for i in (0, 1)]
                probe = any(under(p, self.PROBE) for p in actors+colliders)
                if not any(robot) and not probe:
                    continue
                offset = int(header.contact_data_offset)
                if offset < 0 or count < 0 or offset+count > len(data):
                    raise RuntimeError('Invalid contact buffer range')
                points = []
                for index in range(offset, offset+count):
                    item = data[index]
                    separation = float(item.separation)
                    if not math.isfinite(separation):
                        raise ValueError('Nonfinite contact separation')
                    # Exclude PhysX speculative near contacts. Touch tolerance
                    # of 1 mm is explicitly retained in the output contract.
                    if separation <= .001:
                        points.append(dict(position=vector(item.position), normal=vector(item.normal),
                                           impulse=vector(item.impulse), separation_m=separation))
                if not points:
                    continue
                record = dict(physics_s=stamp, sim_s=None if self.origin is None else stamp-self.origin,
                              phase='task' if self.armed else 'settling', actors=actors,
                              colliders=colliders, points=points)
                if probe:
                    if not self.probe_contact:
                        self.first_probe_contact = dict(record, classification='positive_control')
                        self.log(self.first_probe_contact)
                    self.probe_contact = True
                    continue
                if all(robot):
                    continue  # robot self contacts are separate from environment contacts
                self.robot_headers += 1
                other = colliders[1 if robot[0] else 0] or actors[1 if robot[0] else 0]
                if not other or other == '/':
                    raise RuntimeError('Could not resolve environment contact path')
                if ground_support(other, points):
                    self.support_headers += 1
                    self.task_support_headers += int(self.armed)
                    self.support_colliders.add(other)
                    if self.first_support_contact is None:
                        self.first_support_contact = dict(record, classification='floor_support')
                        self.log(self.first_support_contact)
                else:
                    record.update(classification='obstacle_contact', other_collider=other)
                    target = self.collisions if self.armed else self.startup_collisions
                    target.append(record)
                    self.log(record)
        except BaseException:
            self.error = traceback.format_exc()

    def arm(self, origin):
        if self.error:
            raise RuntimeError('Contact callback failed: '+self.error)
        if not self.probe_contact or not self.support_headers:
            raise RuntimeError('Contact self-check missing positive-control or robot-floor evidence')
        if self.startup_collisions:
            raise RuntimeError('Robot already touches an obstacle during settling')
        self.origin = origin
        self.arm_callback_count = self.callbacks
        self.armed = True

    def arm_episode(self, origin):
        """Start a fresh episode after a paused PhysX reset, keeping callback checks active."""
        if self.error:
            raise RuntimeError('Contact callback failed: '+self.error)
        if not self.probe_contact or not self.support_headers:
            raise RuntimeError('Contact self-check missing positive-control or robot-floor evidence')
        if self.startup_collisions:
            raise RuntimeError('Robot touched an obstacle during episode reset')
        self.collisions = []
        self.task_support_headers = 0
        self.origin = origin
        self.arm_callback_count = self.callbacks
        self.armed = True

    def end_episode(self):
        self.armed = False
        result = list(self.collisions)
        self.startup_collisions = []
        return result

    def summary(self):
        task_callbacks = self.callbacks-self.arm_callback_count if self.armed else 0
        verified = (self.armed and self.probe_contact and self.support_headers > 0 and not self.error
                    and task_callbacks > 0 and (self.task_support_headers > 0 or bool(self.collisions)))
        return dict(method='PhysX per-rigid-body contact reports, threshold=0',
                    verified=bool(verified), error=self.error,
                    collision_detected=bool(self.collisions) if verified else None,
                    obstacle_contact_reports=len(self.collisions),
                    first_obstacle_contact=self.collisions[0] if self.collisions else None,
                    positive_control_passed=self.probe_contact,
                    positive_control_evidence=self.first_probe_contact,
                    robot_floor_evidence=self.first_support_contact,
                    robot_rigid_bodies=self.body_paths, callback_count=self.callbacks,
                    robot_contact_headers=self.robot_headers, floor_support_headers=self.support_headers,
                    task_callback_count=task_callbacks,
                    task_floor_support_headers=self.task_support_headers,
                    floor_colliders=sorted(self.support_colliders),
                    startup_obstacle_contacts=len(self.startup_collisions),
                    touch_separation_tolerance_m=.001,
                    support_rule='all contact points |z|<=0.035m and |normal.z|>=0.95; excludes RandomObjects',
                    clock='physics callback timestamp; callback ordering can differ by one physics step')

    def close(self):
        self.subscription = None
        self.stream.close()
