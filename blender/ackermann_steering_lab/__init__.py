"""Ackermann Steering Lab - Blender add-on.

Builds a parametric vehicle and the Ackermann steering guidelines of all four
wheels (tyre tracks, centre lines, radius lines, axle lines, turn centre, body
traces, swept envelope) in the 3D viewport. Every parameter is in millimetres
and editable from the sidebar (N panel > Ackermann). Exports the setup as a
header-only C++ file, same as the web version.
"""

bl_info = {
    "name": "Ackermann Steering Lab",
    "author": "vpath",
    "version": (1, 0, 0),
    "blender": (3, 6, 0),
    "location": "View3D > Sidebar > Ackermann",
    "description": "Parametric Ackermann steering geometry with per-wheel guidelines and C++ export",
    "category": "3D View",
    "doc_url": "https://github.com/vanarasai/ackermann-steering-lab",
}

import math

import bpy
from bpy.app.handlers import persistent
from bpy.props import BoolProperty, EnumProperty, FloatProperty, PointerProperty, StringProperty
from bpy_extras.io_utils import ExportHelper

from . import kinematics as K
if "_state" in globals():             # support "Reload Scripts"
    import importlib
    K = importlib.reload(K)

ROOT_COLL = "Ackermann Steering Lab"
GUIDE_COLL = "ASL Guides"
VEHICLE_COLL = "ASL Vehicle"
MM = 0.001                            # mm -> Blender metres
_state = {"busy": False, "built_steer": None}


# --------------------------------------------------------------------------- helpers

def _srgb_to_linear(c):
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def _hex(h, alpha=1.0):
    h = h.lstrip("#")
    return tuple(_srgb_to_linear(int(h[i:i + 2], 16) / 255) for i in (0, 2, 4)) + (alpha,)


def _tint(hex_col, t=0.35):
    """Mix a hex colour toward white so labels read on dark and light backgrounds."""
    h = hex_col.lstrip("#")
    return "#" + "".join(f"{round(int(h[i:i + 2], 16) + (255 - int(h[i:i + 2], 16)) * t):02x}" for i in (0, 2, 4))


def _material(name, hex_col, alpha=1.0, emission=0.0):
    mat = bpy.data.materials.get(name)
    if mat is None:
        mat = bpy.data.materials.new(name)
    col = _hex(hex_col, alpha)
    mat.diffuse_color = col                         # solid-mode viewport colour
    if getattr(mat, "use_nodes", True) is False:
        try:
            mat.use_nodes = True
        except AttributeError:
            pass
    nt = mat.node_tree
    bsdf = nt and next((n for n in nt.nodes if n.type == "BSDF_PRINCIPLED"), None)
    if bsdf:
        inp = bsdf.inputs
        inp["Base Color"].default_value = col
        if "Alpha" in inp:
            inp["Alpha"].default_value = alpha
        if "Roughness" in inp:
            inp["Roughness"].default_value = 0.8
        em = inp.get("Emission Color") or inp.get("Emission")
        if em is not None and emission > 0:
            em.default_value = col
            if "Emission Strength" in inp:
                inp["Emission Strength"].default_value = emission
    if alpha < 1.0:
        if hasattr(mat, "surface_render_method"):
            mat.surface_render_method = "BLENDED"
        elif hasattr(mat, "blend_method"):
            mat.blend_method = "BLEND"
        if hasattr(mat, "use_backface_culling"):
            mat.use_backface_culling = False
    return mat


def _collection(name, parent):
    coll = bpy.data.collections.get(name)
    if coll is None:
        coll = bpy.data.collections.new(name)
    if coll.name not in parent.children:
        parent.children.link(coll)
    return coll


def _clear(coll):
    for obj in list(coll.objects):
        data = obj.data
        bpy.data.objects.remove(obj, do_unlink=True)
        if data is not None and data.users == 0:
            if isinstance(data, bpy.types.Mesh):
                bpy.data.meshes.remove(data)
            elif isinstance(data, bpy.types.Curve):
                bpy.data.curves.remove(data)


def _link(obj, coll, parent=None, color=None):
    coll.objects.link(obj)
    if parent is not None:
        obj.parent = parent
    if color is not None:
        obj.color = _hex(color)
    return obj


def _mesh(name, verts, faces, mat, coll, parent=None, edges=()):
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts, list(edges), faces)
    me.update()
    if mat:
        me.materials.append(mat)
    return _link(bpy.data.objects.new(name, me), coll, parent)


def _box(name, x0, x1, y0, y1, z0, z1, mat, coll, parent=None):
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
         (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    f = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    return _mesh(name, v, f, mat, coll, parent)


def _cylinder_x(name, r, width, mat, coll, parent, seg=32):
    """Wheel: cylinder whose axis is the local X axis, centred on the origin."""
    v, f = [], []
    for side in (-width / 2, width / 2):
        for i in range(seg):
            a = 2 * math.pi * i / seg
            v.append((side, r * math.cos(a), r * math.sin(a)))
    for i in range(seg):
        j = (i + 1) % seg
        f.append((i, j, seg + j, seg + i))
    f.append(tuple(reversed(range(seg))))
    f.append(tuple(range(seg, 2 * seg)))
    # a spoke stripe so wheel rotation is visible
    s = width / 2 + 0.0005
    for side in (-s, s):
        b = len(v)
        v += [(side, -r * 0.08, -r * 0.85), (side, r * 0.08, -r * 0.85), (side, r * 0.08, r * 0.85), (side, -r * 0.08, r * 0.85)]
        f.append((b, b + 1, b + 2, b + 3) if side > 0 else (b + 3, b + 2, b + 1, b))
    obj = _mesh(name, v, f, mat, coll, parent)
    return obj


def _curve(name, polylines, width, mat, coll, z):
    cu = bpy.data.curves.new(name, "CURVE")
    cu.dimensions = "3D"
    cu.bevel_depth = width / 2
    cu.bevel_resolution = 0
    for pts in polylines:
        if len(pts) < 2:
            continue
        sp = cu.splines.new("POLY")
        sp.points.add(len(pts) - 1)
        for i, (x, y) in enumerate(pts):
            sp.points[i].co = (x * MM, y * MM, z, 1.0)
    if mat:
        cu.materials.append(mat)
    return _link(bpy.data.objects.new(name, cu), coll)


def _dashes(pts, dash, gap=None):
    """Split a polyline (mm) into dash segments."""
    gap = dash * 0.6 if gap is None else gap
    out, cur, on, left = [], [pts[0]], True, dash
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        t = 0.0
        while seg - t > left:
            t += left
            p = (x0 + (x1 - x0) * t / seg, y0 + (y1 - y0) * t / seg)
            if on:
                cur.append(p)
                out.append(cur)
            cur = [p]
            on = not on
            left = dash if on else gap
        left -= seg - t
        if on:
            cur.append((x1, y1))
    if on and len(cur) > 1:
        out.append(cur)
    return out


def _ribbon(name, a, b, mat, coll, z):
    n = len(a)
    v = [(x * MM, y * MM, z) for x, y in a] + [(x * MM, y * MM, z) for x, y in b]
    f = [(i, i + 1, n + i + 1, n + i) for i in range(n - 1)]
    obj = _mesh(name, v, f, mat, coll)
    return obj


def _text(name, body, x, y, size, mat, coll, align="CENTER", z=0.01, parent=None):
    cu = bpy.data.curves.new(name, "FONT")
    cu.body = body
    cu.size = size
    cu.align_x = align
    cu.align_y = "CENTER"
    if mat:
        cu.materials.append(mat)
    obj = _link(bpy.data.objects.new(name, cu), coll, parent)
    obj.location = (x * MM, y * MM, z)
    return obj


# --------------------------------------------------------------------------- properties

def params(pr):
    return dict(
        wheelbase=pr.wheelbase, trackFront=pr.track_front, trackRear=pr.track_rear,
        overhangFront=pr.overhang_front, overhangRear=pr.overhang_rear,
        bodyWidth=pr.body_width, bodyHeight=pr.body_height,
        wheelDiameter=pr.wheel_diameter, wheelWidth=pr.wheel_width,
        maxSteer=pr.max_steer, steerRatio=pr.steer_ratio, steer=pr.steer,
        ackermann=pr.ackermann, rearSteerRatio=pr.rear_steer_ratio,
        pathLength=pr.path_length, fullCircle=pr.full_circle,
    )


def _on_change(self, context):
    if _state["busy"]:
        return
    scene = context.scene if context else bpy.context.scene
    if self.live_update and bpy.data.collections.get(ROOT_COLL):
        build(scene)


def _on_anim(self, context):
    if not _state["busy"]:
        place(context.scene if context else bpy.context.scene)


def _on_preset(self, context):
    pre = K.PRESETS.get(self.preset)
    if not pre:
        return
    _state["busy"] = True
    try:
        mapping = dict(wheelbase="wheelbase", trackFront="track_front", trackRear="track_rear",
                       overhangFront="overhang_front", overhangRear="overhang_rear", bodyWidth="body_width",
                       bodyHeight="body_height", wheelDiameter="wheel_diameter", wheelWidth="wheel_width",
                       maxSteer="max_steer", steerRatio="steer_ratio", pathLength="path_length")
        for k, attr in mapping.items():
            setattr(self, attr, pre[k])
        self.steer = max(-self.max_steer, min(self.max_steer, self.steer))
    finally:
        _state["busy"] = False
    _on_change(self, context)


def _mm(name, default, lo=1.0, hi=50000.0, desc=""):
    return FloatProperty(name=name, default=default, min=lo, soft_max=hi, step=1000, precision=0,
                         description=desc + " (mm)", update=_on_change)


def _flag(name, default=True, desc=""):
    return BoolProperty(name=name, default=default, description=desc, update=_on_change)


class ASL_Props(bpy.types.PropertyGroup):
    preset: EnumProperty(name="Preset", items=[(k, k, f"{k} dimensions") for k in K.PRESETS],
                         default="Sedan", update=_on_preset)
    live_update: BoolProperty(name="Live update", default=True,
                              description="Rebuild the geometry as soon as a parameter changes")

    # steering
    steer: FloatProperty(name="Steer δ", default=25.0, min=-89.0, max=89.0, soft_min=-60, soft_max=60, precision=1,
                         description="Centre (bicycle-model) steer angle in degrees: − = left, + = right. Clamped to the max lock",
                         update=_on_change)
    max_steer: FloatProperty(name="Max lock", default=38.0, min=1.0, max=80.0, precision=1,
                             description="Steering lock of the centre angle (degrees)", update=_on_change)
    ackermann: FloatProperty(name="Ackermann %", default=100.0, min=-100.0, max=200.0, soft_min=-50, soft_max=150,
                             precision=0, subtype="PERCENTAGE",
                             description="100 = true Ackermann, 0 = parallel steer, negative = anti-Ackermann",
                             update=_on_change)
    rear_steer_ratio: FloatProperty(name="Rear steer ratio", default=0.0, min=-1.0, max=1.0, precision=2,
                                    description="Rear angle = −ratio × front angle (+ = counter-phase, − = crab)",
                                    update=_on_change)
    steer_ratio: FloatProperty(name="Steering ratio", default=15.0, min=0.1, max=40.0, precision=1,
                               description="Steering-wheel degrees per road-wheel degree", update=_on_change)

    # vehicle (mm)
    wheelbase: _mm("Wheelbase", 2850, desc="Front to rear axle")
    track_front: _mm("Front track", 1580, desc="Front wheel centre to centre")
    track_rear: _mm("Rear track", 1600, desc="Rear wheel centre to centre")
    overhang_front: _mm("Front overhang", 950, lo=0.0, desc="Front axle to front bumper")
    overhang_rear: _mm("Rear overhang", 1050, lo=0.0, desc="Rear axle to rear bumper")
    body_width: _mm("Body width", 1850)
    body_height: _mm("Body height", 1450)
    wheel_diameter: _mm("Wheel diameter", 680)
    wheel_width: _mm("Tyre width", 225)

    # guidelines
    path_length: _mm("Path length", 14000, hi=200000.0, desc="Length of the drawn guidelines")
    full_circle: _flag("Full circle", False, "Draw the whole turning circle")
    wheel_select: EnumProperty(name="Select wheels", default="SIDE", update=_on_change, items=[
        ("SIDE", "By turn side", "Inner / outer wheels - stays correct when you switch between left and right turns"),
        ("WHEEL", "By wheel", "Physical wheels FL / FR / RL / RR")])
    show_fl: _flag("FL", desc="Front-left wheel guidelines")
    show_fr: _flag("FR", desc="Front-right wheel guidelines")
    show_rl: _flag("RL", desc="Rear-left wheel guidelines")
    show_rr: _flag("RR", desc="Rear-right wheel guidelines")
    show_outer_front: _flag("Outer front")
    show_inner_front: _flag("Inner front")
    show_outer_rear: _flag("Outer rear")
    show_inner_rear: _flag("Inner rear")
    show_tracks: _flag("Tyre tracks")
    show_centre_lines: _flag("Wheel centre lines")
    show_radius_lines: _flag("Radius lines")
    show_axis_lines: _flag("Axle lines")
    show_body_trace: _flag("Body corner traces")
    show_envelope: _flag("Swept envelope")
    show_labels: _flag("Labels")
    show_ground: _flag("Ground plane")
    body_display: EnumProperty(name="Body", default="WIRE", update=_on_change, items=[
        ("WIRE", "Wire", "Body drawn as wireframe so guidelines stay visible"),
        ("SOLID", "Solid", "Translucent solid body"),
        ("HIDDEN", "Hidden", "No body")])

    # animation
    animate: BoolProperty(name="Drive on timeline", default=False, update=_on_anim,
                          description="Move the vehicle along its path as the timeline plays")
    speed: FloatProperty(name="Speed (mm/s)", default=3000.0, min=1.0, soft_max=20000.0, precision=0,
                         description="Rear-axle-centre speed", update=_on_anim)


# --------------------------------------------------------------------------- scene building

def _show_wheel(pr, w):
    if pr.wheel_select == "WHEEL":
        return getattr(pr, "show_" + w.name.lower())
    return getattr(pr, {"OuterFront": "show_outer_front", "InnerFront": "show_inner_front",
                        "OuterRear": "show_outer_rear", "InnerRear": "show_inner_rear"}[w.role])


def build(scene):
    pr = scene.ackermann_lab
    p = params(pr)
    s = K.solve(p)
    root = _collection(ROOT_COLL, scene.collection)
    vcoll = _collection(VEHICLE_COLL, root)
    gcoll = _collection(GUIDE_COLL, root)
    _clear(vcoll)
    _clear(gcoll)
    _build_vehicle(pr, p, s, vcoll)
    _build_guides(pr, p, s, gcoll)
    _state["built_steer"] = pr.steer
    place(scene, s)
    return s


def _build_vehicle(pr, p, s, coll):
    r = p["wheelDiameter"] / 2 * MM
    L = p["wheelbase"] * MM
    B = p["bodyWidth"] * MM
    S = max(p["wheelbase"], p["trackFront"], p["trackRear"]) * MM

    root = _link(bpy.data.objects.new("ASL_Vehicle", None), coll)
    root.empty_display_type = "ARROWS"
    root.empty_display_size = S * 0.15

    if pr.body_display != "HIDDEN":
        z0 = r * 0.9
        z1 = max(p["bodyHeight"] * MM, z0 + 0.01)
        body = _box("ASL_Body", -B / 2, B / 2, -p["overhangRear"] * MM, L + p["overhangFront"] * MM, z0, z1,
                    _material("ASL_Body", "#cfd8e3", 0.25), coll, root)
        body.display_type = "WIRE" if pr.body_display == "WIRE" else "SOLID"
        body.show_transparent = True
        # heading arrow on the roof
        a = S * 0.12
        y_tip = L + p["overhangFront"] * MM * 0.6
        _mesh("ASL_Heading", [(0, y_tip, z1 + 0.002), (-a / 2, y_tip - a, z1 + 0.002), (a / 2, y_tip - a, z1 + 0.002)],
              [(0, 1, 2)], _material("ASL_Dark", "#3e4c59"), coll, root)

    # chassis H-frame
    dark = _material("ASL_Chassis", "#52606d")
    t = S * 0.015
    zc = r
    _box("ASL_Axle_Front", -p["trackFront"] / 2 * MM, p["trackFront"] / 2 * MM, L - t, L + t, zc - t, zc + t, dark, coll, root)
    _box("ASL_Axle_Rear", -p["trackRear"] / 2 * MM, p["trackRear"] / 2 * MM, -t, t, zc - t, zc + t, dark, coll, root)
    _box("ASL_Spine", -t, t, 0, L, zc - t, zc + t, dark, coll, root)

    for w in s.wheels:
        col = K.WHEEL_COLORS[w.name]
        pivot = _link(bpy.data.objects.new("ASL_Steer_" + w.name, None), coll, root)
        pivot.empty_display_type = "PLAIN_AXES"
        pivot.empty_display_size = r * 0.6
        pivot.location = (w.x * MM, w.y * MM, r)
        pivot.rotation_euler = (0.0, 0.0, -w.angle)              # steer about the vertical axis
        tyre = _cylinder_x("ASL_Wheel_" + w.name, r, p["wheelWidth"] * MM, _material("ASL_" + w.name, col), coll, pivot)
        tyre.color = _hex(col)


def _build_guides(pr, p, s, coll):
    S = max(p["wheelbase"], p["trackFront"], p["trackRear"])        # mm
    k = S / 2850.0                                                   # thickness scale vs. a sedan
    dash = S * 0.05
    far_icr = (not s.straight) and s.Rref > 60 * S
    trace = lambda x, y: K.trace(s, p, x, y)
    grey = _material("ASL_Grey", "#9aa5b1")
    dark = _material("ASL_Dark", "#3e4c59")
    blue = _material("ASL_Radius", "#8faadc")
    icr_blue = _material("ASL_ICR", "#4472c4")

    if pr.show_ground:
        g = S * MM * 30
        _mesh("ASL_Ground", [(-g, -g, -0.001), (g, -g, -0.001), (g, g, -0.001), (-g, g, -0.001)], [(0, 1, 2, 3)],
              _material("ASL_Ground", "#f2f4f7"), coll)

    if pr.show_envelope:
        if s.straight:
            B = p["bodyWidth"]
            a, b = trace(-B / 2, -p["overhangRear"]), trace(B / 2, -p["overhangRear"])
        else:
            a, b = trace(*s.outerCorner), trace(*s.innerPoint)
        _ribbon("ASL_Envelope", a, b, _material("ASL_Envelope", "#b8c2cc", 0.12), coll, 0.0005)

    if pr.show_body_trace:
        for i, c in enumerate(s.corners):
            pts = trace(*c)
            outer = s.outerCorner is not None and c == s.outerCorner
            lines = [pts] if outer else _dashes(pts, dash)
            _curve(f"ASL_BodyTrace_{i}", lines, 8 * k * MM if outer else 5 * k * MM, dark if outer else grey, coll, 0.003)

    for w in s.wheels:
        col = K.WHEEL_COLORS[w.name]
        on = _show_wheel(pr, w)
        mat = _material("ASL_" + w.name, col)
        if on and pr.show_tracks:
            a, b = trace(*w.edges[0]), trace(*w.edges[1])
            _ribbon(f"ASL_Track_{w.name}", a, b, _material(f"ASL_Track_{w.name}", col, 0.45), coll, 0.001)
            _curve(f"ASL_TrackEdges_{w.name}", [a, b], 9 * k * MM, mat, coll, 0.002)
        if on and pr.show_centre_lines:
            _curve(f"ASL_Centre_{w.name}", _dashes(trace(w.x, w.y), dash * 0.6), 10 * k * MM, mat, coll, 0.004)
        if on and not s.straight and not far_icr:
            if pr.show_radius_lines:
                _curve(f"ASL_Radius_{w.name}", _dashes([(w.x, w.y), (s.Xc, s.yc)], dash), 14 * k * MM, blue, coll, 0.005)
            if pr.show_axis_lines:
                to_c = (s.Xc - w.x) * w.ax + (s.yc - w.y) * w.ay
                ln = math.copysign(w.radius * 1.04, to_c)
                _curve(f"ASL_Axle_{w.name}", [[(w.x, w.y), (w.x + w.ax * ln, w.y + w.ay * ln)]], 16 * k * MM, mat, coll, 0.006)
        if pr.show_labels:
            ang = math.degrees(w.angle)
            side = "" if abs(ang) < 0.05 else (" L" if ang < 0 else " R")
            role = "" if s.straight else "  " + w.role.replace("Front", " front").replace("Rear", " rear").lower()
            extra = "" if s.straight or abs(p["ackermann"] - 100) < 0.01 else f"\nideal {math.degrees(w.ideal):.1f}°"
            off = math.copysign(p["wheelDiameter"] * 0.25 + p["wheelWidth"] + S * 0.03, w.x)
            _text(f"ASL_Label_{w.name}", f"{w.name} {abs(ang):.1f}°{side}{role}{extra}", w.x + off, w.y, S * 0.065 * MM,
                  _material(f"ASL_Label_{w.name}", _tint(col)), coll, align="RIGHT" if w.x < 0 else "LEFT", z=p["wheelDiameter"] * MM * 1.1)

    if not s.straight and not far_icr:
        n, rad = 32, S * 0.045 * MM
        cx, cy = s.Xc * MM, s.yc * MM
        v = [(cx, cy, 0.007)] + [(cx + rad * math.cos(2 * math.pi * i / n), cy + rad * math.sin(2 * math.pi * i / n), 0.007) for i in range(n)]
        _mesh("ASL_TurnCentre", v, [(0, i + 1, (i + 1) % n + 1) for i in range(n)], icr_blue, coll)
        _curve("ASL_ICR_Axis", _dashes([(0.0, s.yc), (s.Xc, s.yc)], dash * 0.5), 5 * k * MM,
               _material("ASL_ICR_Axis", "#c5d3ea"), coll, 0.003)
        if pr.show_labels:
            _text("ASL_Label_ICR", f"Turn Centre\nR = {s.Rref:.0f} mm", s.Xc, s.yc - S * 0.17, S * 0.065 * MM, _material("ASL_Label_ICR", _tint("#4472c4")), coll)


def _drive_distance(scene, s, p):
    pr = scene.ackermann_lab
    if not pr.animate:
        return 0.0
    fps = scene.render.fps / scene.render.fps_base
    dist = (scene.frame_current - scene.frame_start) / fps * pr.speed
    total = K.path_length(s, p)
    return dist % total if total > 0 else 0.0


def place(scene, s=None):
    """Put the vehicle at its position along the path for the current frame."""
    pr = scene.ackermann_lab
    p = params(pr)
    s = s or K.solve(p)
    root = bpy.data.objects.get("ASL_Vehicle")
    if root is None:
        return
    dist = _drive_distance(scene, s, p)
    x, y, h = K.pose(s, dist)
    root.location = (x * MM, y * MM, 0.0)
    root.rotation_euler = (0.0, 0.0, h)
    r = p["wheelDiameter"] / 2
    for w in s.wheels:
        tyre = bpy.data.objects.get("ASL_Wheel_" + w.name)
        if tyre:
            roll = dist if s.straight else dist * w.radius / s.Rref
            tyre.rotation_euler = (-roll / r, 0.0, 0.0)


@persistent
def _frame_change(scene, depsgraph=None):
    pr = getattr(scene, "ackermann_lab", None)
    if pr is None or bpy.data.objects.get("ASL_Vehicle") is None:
        return
    rendering = hasattr(bpy.app, "is_job_running") and bpy.app.is_job_running("RENDER")
    if _state["built_steer"] is not None and abs(pr.steer - _state["built_steer"]) > 1e-6 and not rendering:
        build(scene)                     # steer is keyframed / driven: follow it
    elif pr.animate:
        place(scene)


# --------------------------------------------------------------------------- operators

class ASL_OT_build(bpy.types.Operator):
    bl_idname = "ackermann_lab.build"
    bl_label = "Build / Rebuild"
    bl_description = "Create or refresh the vehicle and its steering guidelines"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        build(context.scene)
        return {"FINISHED"}


class ASL_OT_clear(bpy.types.Operator):
    bl_idname = "ackermann_lab.clear"
    bl_label = "Remove"
    bl_description = "Delete everything the add-on created"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        for name in (VEHICLE_COLL, GUIDE_COLL):
            c = bpy.data.collections.get(name)
            if c:
                _clear(c)
                bpy.data.collections.remove(c)
        root = bpy.data.collections.get(ROOT_COLL)
        if root and not root.objects and not root.children:
            bpy.data.collections.remove(root)
        _state["built_steer"] = None
        return {"FINISHED"}


class ASL_OT_top_camera(bpy.types.Operator):
    bl_idname = "ackermann_lab.top_camera"
    bl_label = "Top-view Camera"
    bl_description = "Add (or reframe) an orthographic camera looking straight down at the guidelines"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        scene = context.scene
        p = params(scene.ackermann_lab)
        s = K.solve(p)
        pts = list(s.corners)
        for c in s.corners:
            pts += K.trace(s, p, *c)
        if not s.straight and s.Rref < 60 * max(p["wheelbase"], p["trackFront"]):
            pts.append((s.Xc, s.yc))
        pad = p["wheelbase"] * 0.45
        x0 = min(q[0] for q in pts) - pad
        x1 = max(q[0] for q in pts) + pad
        y0 = min(q[1] for q in pts) - pad * 0.5
        y1 = max(q[1] for q in pts) + pad * 0.5
        cam = bpy.data.objects.get("ASL_TopCamera")
        if cam is None:
            cam = bpy.data.objects.new("ASL_TopCamera", bpy.data.cameras.new("ASL_TopCamera"))
            _collection(ROOT_COLL, scene.collection).objects.link(cam)
        cam.data.type = "ORTHO"
        aspect = scene.render.resolution_x / scene.render.resolution_y
        cam.data.ortho_scale = max(x1 - x0, (y1 - y0) * aspect) * MM
        cam.data.clip_end = 1000
        cam.location = ((x0 + x1) / 2 * MM, (y0 + y1) / 2 * MM, max(50.0, cam.data.ortho_scale * 2))
        cam.rotation_euler = (0.0, 0.0, 0.0)
        scene.camera = cam
        return {"FINISHED"}


class ASL_OT_bake(bpy.types.Operator):
    bl_idname = "ackermann_lab.bake"
    bl_label = "Bake Keyframes"
    bl_description = ("Write the drive animation as keyframes on the vehicle and wheels for the scene frame range, "
                      "so it plays without the add-on (e.g. for FBX/glTF export). Rebuilding replaces the baked objects")
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        scene = context.scene
        pr = scene.ackermann_lab
        if bpy.data.objects.get("ASL_Vehicle") is None:
            build(scene)
        _state["busy"] = True
        pr.animate = True
        s = K.solve(params(pr))
        objs = [bpy.data.objects["ASL_Vehicle"]] + [bpy.data.objects["ASL_Wheel_" + n] for n in K.WHEEL_NAMES]
        cur = scene.frame_current
        for f in range(scene.frame_start, scene.frame_end + 1):
            scene.frame_current = f
            place(scene, s)
            objs[0].keyframe_insert("location", frame=f)
            for o in objs:
                o.keyframe_insert("rotation_euler", frame=f)
        # one NLA track named "Drive" per object -> glTF/FBX exporters merge them into a single "Drive" clip
        for o in objs:
            ad = o.animation_data
            act = ad.action
            act.name = "Drive_" + o.name
            for t in list(ad.nla_tracks):
                if t.name == "Drive":
                    ad.nla_tracks.remove(t)
            track = ad.nla_tracks.new()
            track.name = "Drive"
            track.strips.new("Drive", scene.frame_start, act)
            ad.action = None
        pr.animate = False
        _state["busy"] = False
        scene.frame_set(cur)
        self.report({"INFO"}, f"Baked frames {scene.frame_start}-{scene.frame_end}; 'Drive on timeline' turned off")
        return {"FINISHED"}


def _cpp(scene):
    pr = scene.ackermann_lab
    return K.generate_cpp(params(pr), pr.preset)


class ASL_OT_export_cpp(bpy.types.Operator, ExportHelper):
    bl_idname = "ackermann_lab.export_cpp"
    bl_label = "Export C++ Header"
    bl_description = "Save the current setup as a header-only C++11 file (ackermann_steering.hpp)"
    filename_ext = ".hpp"
    filter_glob: StringProperty(default="*.hpp;*.h", options={"HIDDEN"})

    def invoke(self, context, event):
        self.filepath = "ackermann_steering.hpp"
        return super().invoke(context, event)

    def execute(self, context):
        with open(self.filepath, "w", encoding="utf-8") as fh:
            fh.write(_cpp(context.scene))
        self.report({"INFO"}, f"Wrote {self.filepath}")
        return {"FINISHED"}


class ASL_OT_copy_cpp(bpy.types.Operator):
    bl_idname = "ackermann_lab.copy_cpp"
    bl_label = "Copy C++"
    bl_description = "Copy the generated C++ header to the clipboard"

    def execute(self, context):
        context.window_manager.clipboard = _cpp(context.scene)
        self.report({"INFO"}, "C++ header copied to clipboard")
        return {"FINISHED"}


class ASL_OT_text_cpp(bpy.types.Operator):
    bl_idname = "ackermann_lab.text_cpp"
    bl_label = "Open in Text Editor"
    bl_description = "Put the generated C++ header in a Blender text block named ackermann_steering.hpp"

    def execute(self, context):
        txt = bpy.data.texts.get("ackermann_steering.hpp") or bpy.data.texts.new("ackermann_steering.hpp")
        txt.from_string(_cpp(context.scene))
        for area in context.screen.areas if context.screen else ():
            if area.type == "TEXT_EDITOR":
                area.spaces.active.text = txt
                break
        else:
            self.report({"INFO"}, "Text block 'ackermann_steering.hpp' created - open it in a Text Editor")
        return {"FINISHED"}


# --------------------------------------------------------------------------- UI

class _Panel:
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "Ackermann"


class ASL_PT_main(_Panel, bpy.types.Panel):
    bl_idname = "ASL_PT_main"
    bl_label = "Ackermann Steering Lab"

    def draw(self, context):
        pr = context.scene.ackermann_lab
        col = self.layout.column(align=True)
        col.prop(pr, "preset")
        row = col.row(align=True)
        row.scale_y = 1.3
        row.operator("ackermann_lab.build", icon="AUTO")
        row.operator("ackermann_lab.clear", text="", icon="TRASH")
        col.prop(pr, "live_update")


class ASL_PT_steering(_Panel, bpy.types.Panel):
    bl_label = "Steering"
    bl_parent_id = "ASL_PT_main"

    def draw(self, context):
        pr = context.scene.ackermann_lab
        col = self.layout.column(align=True)
        col.prop(pr, "steer", text="Steer δ (° −L / +R)", slider=True)
        if abs(pr.steer) > pr.max_steer:
            col.label(text=f"Clamped to ±{pr.max_steer:.1f}° lock", icon="ERROR")
        col.prop(pr, "max_steer", text="Max lock (°)")
        col.prop(pr, "ackermann")
        col.prop(pr, "rear_steer_ratio")
        col.prop(pr, "steer_ratio", text="Steering ratio (:1)")


class ASL_PT_vehicle(_Panel, bpy.types.Panel):
    bl_label = "Vehicle (mm)"
    bl_parent_id = "ASL_PT_main"
    bl_options = {"DEFAULT_CLOSED"}

    def draw(self, context):
        pr = context.scene.ackermann_lab
        col = self.layout.column(align=True)
        for a in ("wheelbase", "track_front", "track_rear", "overhang_front", "overhang_rear", "body_width", "body_height"):
            col.prop(pr, a)
        col.separator()
        col.prop(pr, "wheel_diameter")
        col.prop(pr, "wheel_width")


class ASL_PT_guides(_Panel, bpy.types.Panel):
    bl_label = "Guidelines"
    bl_parent_id = "ASL_PT_main"

    def draw(self, context):
        pr = context.scene.ackermann_lab
        lay = self.layout
        lay.prop(pr, "wheel_select")
        grid = lay.grid_flow(columns=2, align=True)
        keys = ("show_fl", "show_fr", "show_rl", "show_rr") if pr.wheel_select == "WHEEL" else \
               ("show_outer_front", "show_inner_front", "show_outer_rear", "show_inner_rear")
        for k in keys:
            grid.prop(pr, k, toggle=True)
        col = lay.column(align=True)
        col.prop(pr, "path_length")
        col.prop(pr, "full_circle")
        grid = lay.grid_flow(columns=2, align=True)
        for k in ("show_tracks", "show_centre_lines", "show_radius_lines", "show_axis_lines",
                  "show_body_trace", "show_envelope", "show_labels", "show_ground"):
            grid.prop(pr, k)
        lay.prop(pr, "body_display", expand=True)


class ASL_PT_animation(_Panel, bpy.types.Panel):
    bl_label = "Animation & Camera"
    bl_parent_id = "ASL_PT_main"
    bl_options = {"DEFAULT_CLOSED"}

    def draw(self, context):
        pr = context.scene.ackermann_lab
        col = self.layout.column(align=True)
        col.prop(pr, "animate")
        col.prop(pr, "speed")
        col.operator("ackermann_lab.bake", icon="KEYFRAME_HLT")
        col.separator()
        col.operator("ackermann_lab.top_camera", icon="CAMERA_DATA")


def _fmt(v):
    return f"{v:,.0f} mm" if math.isfinite(v) else "∞"


class ASL_PT_results(_Panel, bpy.types.Panel):
    bl_label = "Results"
    bl_parent_id = "ASL_PT_main"

    def draw(self, context):
        p = params(context.scene.ackermann_lab)
        s = K.solve(p)
        lock = K.solve(p, p["maxSteer"])
        fl, fr = s.wheels[0], s.wheels[1]
        inner, outer = (fl, fr) if abs(fl.angle) > abs(fr.angle) else (fr, fl)
        rows = [
            ("Turn radius (rear axle)", _fmt(s.Rref)),
            ("Turn centre x, y", "—" if s.straight else f"{s.Xc:,.0f}, {s.yc:,.0f} mm"),
            ("Steering-wheel angle", f"{math.degrees(s.d) * p['steerRatio']:.0f}°"),
            ("Front inner / outer", f"{abs(math.degrees(inner.angle)):.1f}° / {abs(math.degrees(outer.angle)):.1f}°"),
            ("Kerb-to-kerb Ø", _fmt(s.kerb)),
            ("Wall-to-wall Ø", _fmt(s.wall)),
            ("Swept path width", _fmt(s.swept)),
            ("Off-tracking", _fmt(s.offTrack)),
            (f"Min kerb-to-kerb @ {p['maxSteer']:g}°", _fmt(lock.kerb)),
        ]
        col = self.layout.column(align=True)
        for k, v in rows:
            split = col.split(factor=0.55)
            split.label(text=k)
            split.label(text=v)
        col.separator()
        box = col.box().column(align=True)
        hdr = box.split(factor=0.2)
        hdr.label(text="")
        h2 = hdr.split(factor=0.33)
        h2.label(text="Steer")
        h3 = h2.split(factor=0.5)
        h3.label(text="Ideal")
        h3.label(text="Path R")
        for w in s.wheels:
            row = box.split(factor=0.2)
            row.label(text=w.name)
            r2 = row.split(factor=0.33)
            r2.label(text=f"{math.degrees(w.angle):.2f}°")
            r3 = r2.split(factor=0.5)
            r3.label(text=f"{math.degrees(w.ideal):.2f}°")
            r3.label(text=_fmt(w.radius))


class ASL_PT_export(_Panel, bpy.types.Panel):
    bl_label = "Export C++"
    bl_parent_id = "ASL_PT_main"

    def draw(self, context):
        col = self.layout.column(align=True)
        col.operator("ackermann_lab.export_cpp", icon="EXPORT")
        row = col.row(align=True)
        row.operator("ackermann_lab.copy_cpp", icon="COPYDOWN")
        row.operator("ackermann_lab.text_cpp", text="Text Editor", icon="TEXT")


# --------------------------------------------------------------------------- registration

classes = (ASL_Props, ASL_OT_build, ASL_OT_clear, ASL_OT_top_camera, ASL_OT_bake, ASL_OT_export_cpp,
           ASL_OT_copy_cpp, ASL_OT_text_cpp, ASL_PT_main, ASL_PT_steering, ASL_PT_vehicle, ASL_PT_guides,
           ASL_PT_animation, ASL_PT_results, ASL_PT_export)


def register():
    for c in classes:
        bpy.utils.register_class(c)
    bpy.types.Scene.ackermann_lab = PointerProperty(type=ASL_Props)
    if _frame_change not in bpy.app.handlers.frame_change_post:
        bpy.app.handlers.frame_change_post.append(_frame_change)


def unregister():
    if _frame_change in bpy.app.handlers.frame_change_post:
        bpy.app.handlers.frame_change_post.remove(_frame_change)
    del bpy.types.Scene.ackermann_lab
    for c in reversed(classes):
        bpy.utils.unregister_class(c)
