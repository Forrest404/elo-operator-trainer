"""
Read the robot's CAD out of Fusion 360 into plain files. READ-ONLY: it never edits, activates or
saves the document, and it refuses to run on any document but the one named.

It runs inside Fusion (through the Fusion MCP server's read-only script runner), a short piece at a
time so Fusion stays usable: call main() again and again until it prints "done".

    def run(_context):
        import runpy
        ns = runpy.run_path('<repo>/tools/cad/extract_robot.py')
        print(ns['main'](out_dir='<folder outside the repo>', doc_name='master_assembly', budget_s=15))

What it writes (units as Fusion gives them: centimetres, Z up):
  occurrences.jsonl  every occurrence: path, component, visibility, world transform
  groups.jsonl       every rigid group and its members
  joints.jsonl       every joint: type, the two occurrences, origin, axis, limits, value
  bodies.jsonl       one line per body of every distinct component: volume, area, appearance, box,
                     and where its triangles are in the mesh file
  mesh_<n>.bin       float32 vertex coordinates then uint32 triangle indices, in the component's own frame
  state.json         how far it has got (a call that is cut off resumes from here)

The output is the CAD's full detail: keep it out of the repository.
"""
import array
import json
import os
import time

import adsk.core
import adsk.fusion

JOINT_TYPES = {0: 'rigid', 1: 'revolute', 2: 'slider', 3: 'cylindrical', 4: 'pinslot', 5: 'planar', 6: 'ball'}


def _vec(v):
    return None if v is None else [v.x, v.y, v.z]


def _find_design(doc_name):
    app = adsk.core.Application.get()
    target = None
    for d in app.documents:
        if d.dataFile and d.dataFile.name == doc_name:
            target = d
    if target is None:
        raise RuntimeError('"%s" is not open in Fusion' % doc_name)
    design = adsk.fusion.Design.cast(target.products.itemByProductType('DesignProductType'))
    return target, design


def _geometry(g):
    """Origin and axes of a joint's geometry (a JointGeometry, or a JointOrigin wrapping one)."""
    if g is None:
        return None
    try:
        inner = g.geometry  # JointOrigin
        if inner is not None:
            g = inner
    except Exception:
        pass
    out = {}
    for key, attr in (('origin', 'origin'), ('z', 'primaryAxisVector'), ('x', 'secondaryAxisVector'), ('y', 'thirdAxisVector')):
        try:
            out[key] = _vec(getattr(g, attr))
        except Exception:
            out[key] = None
    return out


def _limits(lim):
    return {
        'min': lim.minimumValue if lim.isMinimumValueEnabled else None,
        'max': lim.maximumValue if lim.isMaximumValueEnabled else None,
        'rest': lim.restValue if lim.isRestValueEnabled else None,
    }


def _motion(m):
    t = JOINT_TYPES.get(m.jointType, str(m.jointType))
    out = {'type': t}
    if t == 'revolute':
        rm = adsk.fusion.RevoluteJointMotion.cast(m)
        out['axis'] = _vec(rm.rotationAxisVector)
        out['value'] = rm.rotationValue
        out['limits'] = _limits(rm.rotationLimits)
    elif t == 'slider':
        sm = adsk.fusion.SliderJointMotion.cast(m)
        out['axis'] = _vec(sm.slideDirectionVector)
        out['value'] = sm.slideValue
        out['limits'] = _limits(sm.slideLimits)
    return out


def _path(o):
    return None if o is None else o.fullPathName


def _occurrence(o):
    over = None
    try:
        over = o.appearance.name if o.appearance else None
    except Exception:
        pass
    return {
        'path': o.fullPathName,
        'component': o.component.name,
        'componentId': o.component.id,
        'bulb': o.isLightBulbOn,
        'visible': o.isVisible,
        'grounded': o.isGrounded,
        'transform': list(o.transform2.asArray()),
        'appearance': over,
    }


def _groups(comp, root):
    out = []
    for rg in comp.rigidGroups:
        out.append({
            'name': rg.name,
            'component': comp.name,
            'componentId': comp.id,
            'root': comp == root,
            'suppressed': rg.isSuppressed,
            # a member can be a broken reference (None): it is counted, not listed
            'members': [m.fullPathName for m in rg.occurrences if m is not None],
            'broken': sum(1 for m in rg.occurrences if m is None),
        })
    return out


def _try(fn):
    """A joint can hold a broken reference; one bad property must not lose the rest."""
    try:
        return fn(), None
    except Exception as e:
        return None, str(e)[:100]


def _joint(j, as_built, root):
    rec = {
        'name': j.name, 'asBuilt': as_built,
        'parent': j.parentComponent.name, 'parentId': j.parentComponent.id, 'root': j.parentComponent == root,
        'suppressed': j.isSuppressed,
    }
    errors = {}
    getters = {
        'one': lambda: _path(j.occurrenceOne),
        'two': lambda: _path(j.occurrenceTwo),
        'geometryOne': lambda: _geometry(j.geometry if as_built else j.geometryOrOriginOne),
        'geometryTwo': lambda: None if as_built else _geometry(j.geometryOrOriginTwo),
        'motion': lambda: _motion(j.jointMotion),
    }
    for key, fn in getters.items():
        rec[key], err = _try(fn)
        if err:
            errors[key] = err
    if errors:
        rec['errors'] = errors
    return rec


def _mesh(body):
    mesh = None
    try:
        mesh = body.meshManager.displayMeshes.bestMesh
    except Exception:
        mesh = None
    if mesh is None or mesh.triangleCount == 0:
        try:
            calc = body.meshManager.createMeshCalculator()
            calc.setQuality(adsk.fusion.TriangleMeshQualityOptions.LowQualityTriangleMesh)
            mesh = calc.calculate()
        except Exception:  # a body with nothing to tessellate
            mesh = None
    return mesh


PHASES = ['occurrences', 'groups', 'joints', 'bodies']
MAX_FACES = 4000


def _bodies(comp, i, out_dir):
    """Every body of one component: measurements, and its triangles into mesh_<i>.bin."""
    mesh_name = 'mesh_%04d.bin' % i
    offset = 0
    lines = []
    blobs = []
    for body in comp.bRepBodies:
        rec = {
            'component': comp.name, 'componentId': comp.id, 'body': body.name,
            'solid': body.isSolid, 'bulb': body.isLightBulbOn,
            'appearance': body.appearance.name if body.appearance else None,
        }
        bb = body.boundingBox
        rec['box'] = [_vec(bb.minPoint), _vec(bb.maxPoint)]
        rec['faces'] = body.faces.count
        if rec['faces'] > MAX_FACES:
            # a body converted from a scan or an STL (the wheels): Fusion needs most of a minute to
            # measure or tessellate one, so only its box is kept
            rec['heavy'] = True
            lines.append(rec)
            continue
        try:
            rec['volume'] = body.volume
            rec['area'] = body.area
        except Exception as e:  # a body Fusion cannot measure: the mesh still gives a volume
            rec['volume'] = None
            rec['area'] = None
            rec['error'] = str(e)[:120]
        mesh = _mesh(body)
        if mesh is not None and mesh.triangleCount > 0:
            v = array.array('f', mesh.nodeCoordinatesAsFloat)
            t = array.array('I', mesh.nodeIndices)
            rec['mesh'] = {'file': mesh_name, 'offset': offset, 'floats': len(v), 'indices': len(t)}
            offset += v.itemsize * len(v) + t.itemsize * len(t)
            blobs.append(v)
            blobs.append(t)
        lines.append(rec)
    if blobs:
        with open(os.path.join(out_dir, mesh_name), 'wb') as f:
            for b in blobs:
                b.tofile(f)
    return lines


def main(out_dir, doc_name='master_assembly', budget_s=10.0):
    t0 = time.time()
    doc, design = _find_design(doc_name)
    root = design.rootComponent
    os.makedirs(out_dir, exist_ok=True)
    state_path = os.path.join(out_dir, 'state.json')
    state = {'phase': PHASES[0], 'next': 0, 'document': {'name': doc_name, 'version': doc.dataFile.versionNumber, 'unit': 'cm', 'up': 'z'}}
    if os.path.exists(state_path):
        with open(state_path) as f:
            state = json.load(f)
    if state['phase'] == 'done':
        return 'done (nothing left to read); document modified: %s' % doc.isModified

    phase = state['phase']
    i = state['next']
    if phase == 'occurrences':
        items = root.allOccurrences
        n = items.count
        get = lambda k: [_occurrence(items.item(k))]
    elif phase == 'groups':
        items = design.allComponents
        n = items.count
        get = lambda k: _groups(items.item(k), root)
    elif phase == 'joints':
        a = list(root.allJoints)
        b = list(root.allAsBuiltJoints)
        n = len(a) + len(b)
        get = lambda k: [_joint(a[k], False, root) if k < len(a) else _joint(b[k - len(a)], True, root)]
    else:
        items = design.allComponents
        n = items.count
        get = lambda k: _bodies(items.item(k), k, out_dir)

    wrote = 0
    with open(os.path.join(out_dir, phase + '.jsonl'), 'a') as out:
        while i < n and time.time() - t0 < budget_s:
            for rec in get(i):
                out.write(json.dumps(rec) + '\n')
                wrote += 1
            i += 1
            # the cursor is saved after every item, so a call that is cut off loses at most one
            out.flush()
            state['next'] = i
            with open(state_path, 'w') as f:
                json.dump(state, f)
    if i >= n:
        k = PHASES.index(phase) + 1
        state['phase'] = PHASES[k] if k < len(PHASES) else 'done'
        state['next'] = 0
        with open(state_path, 'w') as f:
            json.dump(state, f)
    return '%s %d/%d, %d records this call (%.1f s); next: %s; document modified: %s' % (
        phase, i, n, wrote, time.time() - t0, state['phase'], doc.isModified)
