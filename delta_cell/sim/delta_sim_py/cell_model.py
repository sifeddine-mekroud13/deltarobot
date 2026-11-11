"""Sim-side additions to the copied MJCF for the task (Milestone 3). The MJCF file is never edited: these
are added to its MjSpec when the model is loaded (model.Model(cell=True)).

  - Belt: the MJCF has one static collision box for the belt. It is switched off and replaced by short
    tiles on slide joints that follow the conveyor (set kinematically from the MCU conveyor count every
    physics step) and wrap round once they have passed the drive roller. A cap in contact with them rides
    by friction and falls off the real belt end into the chute. Chosen over a single long moving box (it
    would carry caps past the end of the belt) and over driving caps by setting their velocity (contact
    friction then fights the imposed speed every step). A cap that is only riding the belt is carried
    kinematically instead (see cell.py): same motion, no contact cost.
  - Caps: a pool of free bodies (cylinders) parked on a shelf away from the cell (resting, so they sleep);
    spawning sets each one's size, mass and colour. One grip weld (platform to the gripped cap).
  - Bins, overflow chute and tote: collision shapes placed from the CAD meshes' own vertices and robot.yaml.
  - Overhead camera at cell.camera_pos looking down (image long axis across the belt), field of view from
    cell.camera.view_across; the two LED bars of the camera head as lights.
  - The CAD sample caps baked into the static cell meshes are removed (their triangles collapsed) so the
    camera does not see them.
Collision bits: caps contype 1, static cell shapes 2, belt tiles 4 (both conaffinity 0). A cap's
conaffinity is 7 on the belt and 3 once it has passed the drive roller, so caps touch caps, bins and the
chute, tiles only while on the belt, and nothing else touches anything new (the robot's geoms have
contype 0 in the MJCF).
"""
import mujoco
import numpy as np

N_CAPS = 40                  # pool size: caps on the belt (~25 at 60/min) + recently placed ones (oldest recycled first)
TILE_LEN = 0.040             # belt tile length (m): how far a cap can overhang the drive roller (it is then over the chute)
PARK = np.array([1.0, 1.0, -0.2])   # parking spot for unused caps, away from everything
CAP_GROUP = dict(contype=1, conaffinity=7)      # touches caps (1), static shapes (2), belt tiles (4)
STATIC_GROUP = dict(contype=2, conaffinity=0)
TILE_GROUP = dict(contype=4, conaffinity=0)
SAMPLE_CAP_MESHES = ("cell_red", "cell_white", "cell_yellow", "cell_pcb_blue", "cell_pcb_green")


CAP_SIDES = 16
CAP_R0, CAP_H0 = 0.015, 0.012          # size the cap meshes are built at (rescaled per cap)


def cap_prism(r, h, n=CAP_SIDES):
    """Vertices of an n-sided prism around a cylinder of radius r, height h, centred on the origin
    (corners on the circle)."""
    a = np.arange(n) * 2 * np.pi / n
    ring = np.column_stack([r * np.cos(a), r * np.sin(a)])
    return np.vstack([np.column_stack([ring, np.full(n, -h / 2)]), np.column_stack([ring, np.full(n, h / 2)])])


def _world_verts(m, d, mesh_name):
    mi = m.mesh(mesh_name).id
    g = [i for i in range(m.ngeom) if m.geom_dataid[i] == mi and m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH][0]
    v = m.mesh_vert[m.mesh_vertadr[mi]: m.mesh_vertadr[mi] + m.mesh_vertnum[mi]]
    return d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T


def _quat_from_axes(x, y):
    z = np.cross(x, y)
    R = np.column_stack([x, y, z]).astype(float)
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, R.flatten())
    return q


def n_tiles(cfg):
    x0, x1 = cfg["cell"]["belt_x_range"]
    return int(np.ceil((x1 - x0) / TILE_LEN)) + 2


def camera_fovy(cfg):
    """Vertical field of view (deg): the image rows run along the belt (x), the columns across it (y)."""
    c = cfg["cell"]
    w, h = c["camera"]["resolution"]
    along = c["camera"]["view_across"] * h / w                  # m seen along the belt at the belt plane
    dist = c["camera_pos"][2] - c["belt_z"]
    return float(np.degrees(2 * np.arctan(along / 2 / dist)))


def add_cell(spec, cfg, raw_path):
    """Add belt tiles, cap pool, welds, bins, chute, tote, camera and lights to spec."""
    c = cfg["cell"]
    raw = mujoco.MjModel.from_xml_path(raw_path)
    rd = mujoco.MjData(raw)
    mujoco.mj_forward(raw, rd)
    yc, bw, bz = c["belt_centre_y"], c["belt_width"], c["belt_z"]
    x0, x1 = c["belt_x_range"]

    # belt colour (robot.yaml cell.belt_rgb): the CAD's green belt becomes the agreed mid-grey neutral
    spec.material("m_conv_belt").rgba = [*c["belt_rgb"], 1.0]
    # MuJoCo lights per vertex: the CAD belt's top is ~10 large triangles whose corners lie outside the LED
    # bars' spot cones, so it rendered at a third of its brightness (L* 13 instead of 50). A plane is drawn as
    # a fine grid of quads: the visible top of the belt is one, 0.2 mm over the CAD surface (visual only).
    spec.worldbody.add_geom(name="belt_top_visual", type=mujoco.mjtGeom.mjGEOM_PLANE,
                            size=[(x1 - x0) / 2, bw / 2, 0.005], pos=[(x0 + x1) / 2, yc, bz + 0.0002],
                            material="m_conv_belt", contype=0, conaffinity=0, group=1)
    # the static belt collision box of the MJCF is replaced by the tiles
    g = spec.geom("belt_surface")
    g.contype, g.conaffinity = 0, 0
    for k in range(n_tiles(cfg)):
        b = spec.worldbody.add_body(name=f"tile{k}", pos=[x0, yc, bz - 0.001])
        b.mass, b.inertia, b.ipos = 1.0, [1e-3] * 3, [0, 0, 0]
        b.add_joint(name=f"tile{k}", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0], armature=1e3)
        b.add_geom(name=f"tile{k}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[TILE_LEN / 2, bw / 2, 0.001],
                   friction=[1.0, 0.005, 0.0001], group=3, rgba=[0, 0, 0, 0], **TILE_GROUP)

    # parking shelf: unused caps rest on it (resting bodies fall asleep, so the pool costs little)
    spec.worldbody.add_geom(name="park_shelf", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.05 * N_CAPS / 2 + 0.05, 0.05, 0.005],
                            pos=[PARK[0] + 0.05 * (N_CAPS - 1) / 2, PARK[1], PARK[2] - 0.005], group=3, rgba=[0, 0, 0, 0],
                            **STATIC_GROUP)
    # cap pool
    for k in range(N_CAPS):
        b = spec.worldbody.add_body(name=f"cap{k}", pos=PARK + [0.05 * k, 0, 0.006])
        b.mass, b.inertia, b.ipos = 0.004, [1e-7] * 3, [0, 0, 0]   # ipos must be set: it defaults to the body pos
        b.add_freejoint(name=f"cap{k}")
        # collision: a 16-sided convex prism of the cap (its own mesh, rescaled to each cap at spawn; caps.py).
        # Contacts 2 ms stiff (MuJoCo's default 20 ms lets a dropped 5 g cap sink ~7 mm, through a bin floor).
        spec.add_mesh(name=f"capmesh{k}", uservert=cap_prism(CAP_R0, CAP_H0).ravel().tolist())
        b.add_geom(name=f"cap{k}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"capmesh{k}",
                   friction=[0.8, 0.005, 0.0001], group=3, rgba=[0, 0, 0, 0], condim=3, solref=[0.002, 1],
                   **CAP_GROUP)
        # what the camera and the viewer see: the cylinder
        b.add_geom(name=f"capv{k}", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.015, 0.006, 0], contype=0,
                   conaffinity=0, group=1, rgba=[0.8, 0.1, 0.1, 1], mass=0)

    # one grip weld (platform to a cap), inactive; at grip time its second body is set to the gripped cap.
    # One weld per cap would tie every cap into the robot's constraint island and keep it from sleeping.
    spec.add_equality(name="grip", type=mujoco.mjtEq.mjEQ_WELD, objtype=mujoco.mjtObj.mjOBJ_BODY,
                      name1="platform", name2="cap0", active=False)

    # bins: floor and four walls, from robot.yaml (centres, size) and the bin meshes (depth)
    v = np.vstack([_world_verts(raw, rd, "cell_bin"), _world_verts(raw, rd, "cell_bin_grey")])
    top, bottom = float(v[:, 2].max()), float(v[:, 2].min())
    wall, h = 0.0016, top - bottom
    s = c["bin_size"]
    for k, bx in enumerate(c["bins_x"]):
        by = c["bins_y"]
        body = spec.worldbody.add_body(name=f"bin{k}", pos=[bx, by, bottom])
        kw = dict(type=mujoco.mjtGeom.mjGEOM_BOX, group=3, rgba=[0, 0, 0, 0], **STATIC_GROUP)
        # floor: top surface where the bin's is, 10 mm thick below it (thin shells let fast contacts through)
        body.add_geom(name=f"bin{k}_floor", size=[s / 2, s / 2, 0.005], pos=[0, 0, wall - 0.005], **kw)
        # walls: inner faces where the bin's are, 5 mm thick outward (same reason as the floor)
        t = 0.0025
        inner = s / 2 - wall
        for j, (dx, dy, hx, hy) in enumerate(((inner + t, 0, t, s / 2 + 2 * t), (-(inner + t), 0, t, s / 2 + 2 * t),
                                              (0, inner + t, s / 2 + 2 * t, t), (0, -(inner + t), s / 2 + 2 * t, t))):
            body.add_geom(name=f"bin{k}_wall{j}", size=[hx, hy, h / 2], pos=[dx, dy, h / 2], **kw)

    # overflow chute, from the chute part of the 'print2' mesh: at each end its vertices sit at three heights
    # (underside, floor top, side-wall top); the floor top is the middle one. Side walls at the y extremes.
    v = _world_verts(raw, rd, "cell_print2")
    ch = v[(v[:, 0] > x1) & (v[:, 0] < x1 + 0.15) & (v[:, 2] < bz + 0.04)]
    xa, xb = float(ch[:, 0].min()), float(ch[:, 0].max())
    za = float(np.unique(ch[np.abs(ch[:, 0] - xa) < 0.003][:, 2].round(5))[1])
    zb = float(np.unique(ch[np.abs(ch[:, 0] - xb) < 0.003][:, 2].round(5))[1])
    wall_h = float(ch[np.abs(ch[:, 0] - xa) < 0.003][:, 2].max()) - za
    y_lo, y_hi = float(ch[:, 1].min()), float(ch[:, 1].max())
    ang = np.arctan2(za - zb, xb - xa)
    L = np.hypot(xb - xa, za - zb)
    q = np.array([np.cos(ang / 2), 0, np.sin(ang / 2), 0])       # rotate about +y: slopes down along +x
    # priority 1: the chute's own friction applies (MuJoCo otherwise takes the larger of the two, the cap's)
    kw = dict(type=mujoco.mjtGeom.mjGEOM_BOX, quat=q, group=3, rgba=[0, 0, 0, 0], friction=[0.25, 0.005, 0.0001],
              priority=1, **STATIC_GROUP)
    xm, zm = (xa + xb) / 2, (za + zb) / 2
    spec.worldbody.add_geom(name="chute", size=[L / 2, (y_hi - y_lo) / 2, 0.0015], pos=[xm, (y_lo + y_hi) / 2, zm - 0.0015], **kw)
    for j, y in enumerate((y_lo + 0.001, y_hi - 0.001)):
        spec.worldbody.add_geom(name=f"chute_wall{j}", size=[L / 2, 0.001, wall_h / 2], pos=[xm, y, zm + wall_h / 2], **kw)
    # tote: from the 'bin_red' mesh part past the chute
    v = _world_verts(raw, rd, "cell_bin_red")
    t = v[v[:, 0] > xb - 0.03]
    tx0, tx1, ty0, ty1, tz0, tz1 = (float(t[:, 0].min()), float(t[:, 0].max()), float(t[:, 1].min()),
                                    float(t[:, 1].max()), float(t[:, 2].min()), float(t[:, 2].max()))
    tb = spec.worldbody.add_body(name="tote", pos=[(tx0 + tx1) / 2, (ty0 + ty1) / 2, tz0])
    kw = dict(type=mujoco.mjtGeom.mjGEOM_BOX, group=3, rgba=[0, 0, 0, 0], **STATIC_GROUP)
    hx, hy, hz = (tx1 - tx0) / 2, (ty1 - ty0) / 2, (tz1 - tz0) / 2
    tb.add_geom(name="tote_floor", size=[hx, hy, 0.005], pos=[0, 0, 0.002 - 0.005], **kw)
    for j, (dx, dy, sx, sy) in enumerate(((hx + 0.003, 0, 0.004, hy), (0, hy + 0.003, hx, 0.004), (0, -hy - 0.003, hx, 0.004))):
        tb.add_geom(name=f"tote_wall{j}", size=[sx, sy, hz], pos=[dx, dy, hz], **kw)
    # upstream (-x) wall: in the CAD its top is 8 mm above the chute where they cross (the chute runs through
    # it) and would jam every cap; here it stops 2 mm under the chute surface at that x.
    z_chute = za + (tx0 - xa) * (zb - za) / (xb - xa) - 0.003
    hu = (z_chute - 0.002 - tz0) / 2
    tb.add_geom(name="tote_wall_up", size=[0.001, hy, hu], pos=[-hx, 0, hu], **kw)

    # overhead camera: image rows along +x (flow up the image), columns along -y
    cp = c["camera_pos"]
    spec.worldbody.add_camera(name="overhead", pos=cp, quat=_quat_from_axes([0, -1, 0], [1, 0, 0]), fovy=camera_fovy(cfg))
    # the camera head's two LED bars (CAD: either side of the camera, 62 mm off its axis, under the plate)
    for dy in (-0.062, 0.062):
        spec.worldbody.add_light(name=f"led{'ab'[dy > 0]}", pos=[cp[0], cp[1] + dy, cp[2] + 0.017], dir=[0, 0, -1],
                                 diffuse=[0.55, 0.55, 0.52], specular=[0.1, 0.1, 0.1], cutoff=70, exponent=1,
                                 castshadow=False)
    return dict(bins_top=top, bins_bottom=bottom, chute=(xa, za, xb, zb), tote=(tx0, tx1, ty0, ty1, tz0, tz1))


def strip_sample_caps(m, d, cfg):
    """Collapse the triangles of the CAD's sample caps (on the belt surface) in the static cell meshes."""
    c = cfg["cell"]
    yc, bw, bz = c["belt_centre_y"], c["belt_width"], c["belt_z"]
    x0, x1 = c["belt_x_range"]
    removed = 0
    for name in SAMPLE_CAP_MESHES:
        mi = m.mesh(name).id
        w = _world_verts(m, d, name)
        inside = ((np.abs(w[:, 1] - yc) < bw / 2) & (w[:, 0] > x0) & (w[:, 0] < x1)
                  & (w[:, 2] > bz - 0.0005) & (w[:, 2] < bz + c["caps"]["height"][1]))
        fa, fn = m.mesh_faceadr[mi], m.mesh_facenum[mi]
        faces = m.mesh_face[fa:fa + fn]
        sel = inside[faces].all(axis=1)
        faces[sel] = faces[sel][:, :1]          # degenerate: all three corners on one vertex
        m.mesh_face[fa:fa + fn] = faces
        removed += int(sel.sum())
    return removed
