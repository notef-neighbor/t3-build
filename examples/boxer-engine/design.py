"""Cutaway Twin-Piston Geared Boxer Engine — Flagship T3 Build Hero Mechanism.

21 parametric printable parts, 4 meshing involute gears (16T/32T/16T/16T),
opposed twin reciprocating pistons + articulated connecting rods, front spoked
flywheel crank, top oscillating escapement rocker arm, and real 3D FEA study.
"""

from __future__ import annotations

import math
import cadquery as cq


def involute_gear(teeth, module=2.0, thickness=5.6, bore=9.0, backlash=0.28,
                  phase_deg=0.0, spokes=0, rim_w=4.2, hub_r=7.2, y_center=0.0):
    """Spur involute gear in the XZ plane extruded symmetrically around y_center."""
    rp = module * teeth / 2.0
    ra = rp + 0.88 * module
    rf = max(bore / 2.0 + 1.4, rp - 1.25 * module)
    rb = rp * math.cos(math.radians(20.0))

    def inv(a):
        return math.tan(a) - a

    half_tooth = math.pi / (2.0 * teeth) - backlash / (2.0 * rp)
    alpha_p = math.radians(20.0)
    theta_p = inv(alpha_p)

    r_start = max(rf, rb)
    pts = []
    n_flank = 5
    phase = math.radians(phase_deg)
    for i in range(teeth):
        base = phase + i * 2.0 * math.pi / teeth
        a_root0 = base - math.pi / teeth
        pts.append((rf * math.cos(a_root0), rf * math.sin(a_root0)))
        if rf < rb:
            a_rb = base - half_tooth - theta_p
            pts.append((rf * math.cos(a_rb), rf * math.sin(a_rb)))
        for k in range(n_flank):
            r = r_start + (ra - r_start) * k / (n_flank - 1)
            alpha = math.acos(min(1.0, rb / r))
            ang = base - (half_tooth + theta_p - inv(alpha))
            pts.append((r * math.cos(ang), r * math.sin(ang)))
        for k in range(n_flank - 1, -1, -1):
            r = r_start + (ra - r_start) * k / (n_flank - 1)
            alpha = math.acos(min(1.0, rb / r))
            ang = base + (half_tooth + theta_p - inv(alpha))
            pts.append((r * math.cos(ang), r * math.sin(ang)))
        if rf < rb:
            a_rb2 = base + half_tooth + theta_p
            pts.append((rf * math.cos(a_rb2), rf * math.sin(a_rb2)))

    gear = (
        cq.Workplane("XZ")
        .workplane(offset=-y_center - thickness / 2.0)
        .polyline(pts)
        .close()
        .extrude(thickness)
    )
    if bore > 0:
        hole = (
            cq.Workplane("XZ")
            .workplane(offset=-y_center - thickness)
            .circle(bore / 2.0)
            .extrude(thickness * 2.0)
        )
        gear = gear.cut(hole)

    if spokes > 0 and rf - rim_w > hub_r + 2.2:
        r_in = hub_r + 0.8
        r_out = rf - rim_w
        gap = 2.6
        for s in range(spokes):
            a0 = phase + s * 2.0 * math.pi / spokes + gap / r_in
            a1 = phase + (s + 1) * 2.0 * math.pi / spokes - gap / r_in
            a0o = phase + s * 2.0 * math.pi / spokes + gap / r_out
            a1o = phase + (s + 1) * 2.0 * math.pi / spokes - gap / r_out
            if a1 > a0 + 0.08 and a1o > a0o + 0.08:
                wpts = []
                for k in range(6):
                    a = a0 + (a1 - a0) * k / 5
                    wpts.append((r_in * math.cos(a), r_in * math.sin(a)))
                for k in range(5, -1, -1):
                    a = a0o + (a1o - a0o) * k / 5
                    wpts.append((r_out * math.cos(a), r_out * math.sin(a)))
                cutout = (
                    cq.Workplane("XZ")
                    .workplane(offset=-y_center - thickness)
                    .polyline(wpts)
                    .close()
                    .extrude(thickness * 2.0)
                )
                gear = gear.cut(cutout)
    return gear


def mesh_phase(z1, z2, angle_deg, phi1=0.0):
    """Exact phase offset for gear 2 at center-line angle_deg so tooth meets valley."""
    return angle_deg * (1.0 + z1 / z2) + 180.0 - (z1 / z2) * phi1 + (180.0 / z2)


def cylinder_barrel(side: int, zc: float, y_cyl: float, y_front_cut: float = -10.8):
    """Finned cutaway cylinder barrel on left (-1) or right (+1) side."""
    x_inner = 34.0
    x_outer = 74.0
    length = x_outer - x_inner
    x_mid = side * (x_inner + length / 2.0)

    body = (
        cq.Workplane("YZ")
        .workplane(offset=side * x_inner)
        .center(y_cyl, zc)
        .circle(16.8)
        .extrude(side * length)
    )
    # 5 cooling fins along X
    for k in range(5):
        fx = side * (x_inner + 5.5 + k * 7.6)
        fin = (
            cq.Workplane("YZ")
            .workplane(offset=fx)
            .center(y_cyl, zc)
            .circle(20.5)
            .extrude(side * 2.4)
        )
        body = body.union(fin)

    # Mounting flange at inner end
    flange = (
        cq.Workplane("YZ")
        .workplane(offset=side * (x_inner - 1.0))
        .center(y_cyl, zc)
        .rect(34.0, 35.0)
        .extrude(side * 4.5)
    )
    body = body.union(flange)

    # Precision piston bore (Ø27.6 mm for Ø26.4 mm piston -> 0.6 mm radial clearance)
    bore = (
        cq.Workplane("YZ")
        .workplane(offset=side * (x_inner - 4.0))
        .center(y_cyl, zc)
        .circle(13.8)
        .extrude(side * (length + 8.0))
    )
    body = body.cut(bore)

    # Clean flat front cutaway plane at y_front_cut so gears in front clear completely
    # AND expose the pumping piston inside!
    front_slice = (
        cq.Workplane("XY")
        .box(length + 14.0, 40.0, 50.0)
        .translate((x_mid, y_front_cut - 20.0, zc))
    )
    body = body.cut(front_slice)

    # Additional recessed viewing window into the bore on -Y side
    win = (
        cq.Workplane("XY")
        .box(length - 8.0, 20.0, 17.0)
        .translate((x_mid, y_cyl - 12.0, zc))
    )
    return body.cut(win)


def cylinder_head(side: int, zc: float, y_cyl: float, y_front_cut: float = -10.8):
    """Finned terracotta end cap on outer end of cylinder barrel."""
    x_start = side * 74.6
    cap = (
        cq.Workplane("YZ")
        .workplane(offset=x_start)
        .center(y_cyl, zc)
        .polygon(8, 39.0)
        .extrude(side * 6.0)
    )
    boss = (
        cq.Workplane("YZ")
        .workplane(offset=x_start + side * 6.0)
        .center(y_cyl, zc)
        .circle(9.0)
        .extrude(side * 3.2)
    )
    spark = (
        cq.Workplane("YZ")
        .workplane(offset=x_start + side * 9.2)
        .center(y_cyl, zc)
        .circle(3.6)
        .extrude(side * 4.2)
    )
    head = cap.union(boss).union(spark)
    # Match front plane cleanly if needed
    front_slice = (
        cq.Workplane("XY")
        .box(30.0, 40.0, 50.0)
        .translate((x_start + side * 6.0, y_front_cut - 20.0, zc))
    )
    return head.cut(front_slice)


def build_piston(side: int, wx0: float, zc: float, y_cyl: float):
    """Machined-look piston with dual ring grooves and deep wrist-pin clevis."""
    x_center = wx0 + side * 3.0
    piston = (
        cq.Workplane("YZ")
        .workplane(offset=x_center - side * 8.0)
        .center(y_cyl, zc)
        .circle(13.1)
        .extrude(side * 16.0)
    )
    for g in (3.0, 6.0):
        gx = x_center + side * g
        groove = (
            cq.Workplane("YZ")
            .workplane(offset=gx)
            .center(y_cyl, zc)
            .circle(13.8)
            .circle(11.6)
            .extrude(side * 1.3)
        )
        piston = piston.cut(groove)
    # Wide inner clevis slot so articulating conrod (thick=3.6, end r=4.4) clears at all angles
    slot = (
        cq.Workplane("XY")
        .box(16.0, 5.2, 13.0)
        .translate((wx0 - side * 2.5, y_cyl, zc))
    )
    piston = piston.cut(slot)
    wpin = (
        cq.Workplane("XZ")
        .workplane(offset=-y_cyl - 15.0)
        .center(wx0, zc)
        .circle(2.25)
        .extrude(30.0)
    )
    return piston.cut(wpin)


def wrist_pin(x, y, z):
    # Recess both ends inside the Ø26.2 piston. Bond at the outer cheeks only.
    return (cq.Workplane("XZ", origin=(x, y + 12.5, z))
            .circle(2.1).extrude(25).edges("%Circle").chamfer(0.25))


def build_conrod(x0: float, x1: float, zc: float, y_c: float, thick: float = 3.6):
    """Sculpted I-beam connecting rod from crankpin x0 to wristpin x1 at zc."""
    length = abs(x1 - x0)
    xm = (x0 + x1) / 2.0
    beam = (
        cq.Workplane("XZ")
        .workplane(offset=-y_c - thick / 2.0)
        .center(xm, zc)
        .rect(length, 5.6)
        .extrude(thick)
    )
    big_end = (
        cq.Workplane("XZ")
        .workplane(offset=-y_c - thick / 2.0)
        .center(x0, zc)
        .circle(4.4)
        .extrude(thick)
    )
    small_end = (
        cq.Workplane("XZ")
        .workplane(offset=-y_c - thick / 2.0)
        .center(x1, zc)
        .circle(4.2)
        .extrude(thick)
    )
    rod = beam.union(big_end).union(small_end)
    pocket = (
        cq.Workplane("XZ")
        .workplane(offset=-y_c - thick)
        .center(xm, zc)
        .rect(length - 16.0, 2.2)
        .extrude(thick * 2.0)
    )
    rod = rod.cut(pocket)
    h0 = (
        cq.Workplane("XZ")
        .workplane(offset=-y_c - thick)
        .center(x0, zc)
        .circle(2.85)
        .extrude(thick * 2.0)
    )
    h1 = (
        cq.Workplane("XZ")
        .workplane(offset=-y_c - thick)
        .center(x1, zc)
        .circle(2.3)
        .extrude(thick * 2.0)
    )
    # Open away from the beam. The tapered lead-in spreads the two PETG
    # jaws 0.15 mm each at the 4.6 mm throat, then releases into the Ø5.7 eye.
    outward = 1 if x0 > x1 else -1
    profile = [(0, -2.3), (2.3, -2.3), (5, -3.4), (5, 3.4), (2.3, 2.3), (0, 2.3)]
    mouth = (cq.Workplane("XZ", origin=(x0, y_c + thick, zc))
             .polyline([(outward * x, z) for x, z in profile]).close().extrude(2 * thick))
    return rod.cut(h0).cut(h1).cut(mouth)


def build(d):
    d.title = "Cutaway Twin-Piston Geared Boxer Engine"
    d.printer = "Bambu Lab P1S"

    # Architectural dimensions (mm)
    Zc = 58.0          # Main crankshaft centerline height
    Zu = Zc + 48.35    # Upper 32T reduction gear height (48.0 pitch + 0.35 running clearance)
    R_crank = 10.0     # Crank throw radius -> 20 mm piston stroke
    L_rod = 46.0       # Connecting rod length (center-to-center)

    # Assembly planes (front = -Y, back = +Y)
    Y_FRAME_0 = 26.0   # Rear structural spine: Y in [26, 36] (clears all cylinder fins!)
    Y_FRAME_1 = 36.0
    Y_CYL_L = 4.5      # Left piston & conrod plane: Y in [2.7, 6.3]
    Y_CYL_R = -2.5     # Right piston & conrod plane: Y in [-4.3, -0.7]
    Y_FRONT_CUT = -15.2
    Y_GEARS = -20.0    # 4-gear meshing train: Y in [-22.8, -17.2] (clears piston_right at -15.6!)
    Y_FLY = -28.0      # Front spoked flywheel: Y in [-30.5, -25.5]
    Y_ROCKER = 18.0    # Top oscillating rocker arm cleanly in front of spine: Y in [15.5, 20.5]

    # Auxiliary flanking gear centers (m=2.0, Z1=16, Z3=16 -> 32.0 pitch + 0.35 clearance)
    aux_ang = 32.0
    aux_cd = 32.35
    aux_dx = aux_cd * math.cos(math.radians(aux_ang))
    aux_dz = -aux_cd * math.sin(math.radians(aux_ang))
    Z_aux = Zc + aux_dz

    # 1. Sculpted Crankcase Frame & Base Pedestal (Warm Ivory)
    base = (
        cq.Workplane("XY")
        .rect(136.0, 62.0)
        .extrude(9.5)
        .edges("|Z")
        .fillet(8.0)
        .translate((0.0, 6.0, 0.0))
    )
    spine = (
        cq.Workplane("XZ")
        .workplane(offset=-Y_FRAME_1)
        .moveTo(-48.0, 9.0)
        .lineTo(48.0, 9.0)
        .lineTo(40.0, 114.0)
        .lineTo(22.0, 132.0)
        .lineTo(-22.0, 132.0)
        .lineTo(-40.0, 114.0)
        .close()
        .extrude(Y_FRAME_1 - Y_FRAME_0)
    )
    w_top = (
        cq.Workplane("XZ")
        .workplane(offset=-Y_FRAME_1 - 2.0)
        .center(0.0, 82.0)
        .circle(13.0)
        .extrude(18.0)
    )
    spine = spine.cut(w_top)
    crankcase = base.union(spine)

    # Twin under-cylinder support cradles rising cleanly from the base (Z = 9.0 .. 36.8, clearing cyl fins at 37.5)
    for sx, yc in ((-54.0, Y_CYL_L), (54.0, Y_CYL_R)):
        cradle = (
            cq.Workplane("XY")
            .box(14.0, 16.0, 27.6)
            .translate((sx, yc, 9.0 + 13.8))
        )
        crankcase = crankcase.union(cradle)

    def add_post(cx, cz, r_outer, y_end):
        return (
            cq.Workplane("XZ")
            .workplane(offset=-Y_FRAME_0 - 1.0)
            .center(cx, cz)
            .circle(r_outer)
            .extrude(Y_FRAME_0 + 1.0 - y_end)
        )

    # Fixed cantilevered bearing posts for upper 32T, dual 16T aux gears, and top rocker arm
    crankcase = crankcase.union(add_post(0.0, Zu, 4.4, -24.0))
    crankcase = crankcase.union(add_post(-aux_dx, Z_aux, 3.9, -24.0))
    crankcase = crankcase.union(add_post(aux_dx, Z_aux, 3.9, -24.0))
    crankcase = crankcase.union(add_post(0.0, 124.0, 3.5, Y_ROCKER - 3.5))

    # Two Ø9.8 journals on a 52.6 mm span. The front pedestal slides on
    # after the rear journal is seated, before fitting the gears.
    shaft_r, bearing_r, bond_r = 4.7, 4.9, 4.8
    bearing_hub = add_post(0.0, Zc, 8.0, 10.0)
    main_bore = (
        cq.Workplane("XZ")
        .workplane(offset=-Y_FRAME_1 - 2.0)
        .center(0.0, Zc)
        .circle(bearing_r)
        .extrude(30.0)
    )
    crankcase = crankcase.union(bearing_hub).cut(main_bore)
    front_bearing = (
        cq.Workplane("XZ", origin=(0, -8.0, 9.5))
        .rect(16, Zc - 9.5 + 8, centered=(True, False)).extrude(8.6)
        .edges("|Y and >Z").fillet(7.9)
        .cut(cq.Workplane("XZ", origin=(0, -7, Zc)).circle(bearing_r).extrude(11))
    )
    rear_collar = (cq.Workplane("XZ", origin=(0, 40.4, Zc))
                   .circle(7.5).circle(bond_r).extrude(4))

    # 2. Twin Cutaway Cylinder Barrels (Charcoal Slate)
    cyl_left = cylinder_barrel(-1, Zc, Y_CYL_L, Y_FRONT_CUT)
    cyl_right = cylinder_barrel(+1, Zc, Y_CYL_R, Y_FRONT_CUT)

    # 3. Twin Finned Cylinder Heads (Terracotta)
    head_left = cylinder_head(-1, Zc, Y_CYL_L, Y_FRONT_CUT)
    head_right = cylinder_head(+1, Zc, Y_CYL_R, Y_FRONT_CUT)

    # 4. Authentic Forged Two-Throw Boxer Crankshaft (zero central shaft through conrod planes!)
    # Rear main journal: Y in [7.2, 40.4], including the bonded rear retainer
    rear_journal = (
        cq.Workplane("XZ")
        .workplane(offset=-40.4)
        .center(0.0, Zc)
        .circle(shaft_r)
        .extrude(40.4 - 7.2)
    )
    # Left crank web: Y in [7.0, 9.6] connects (0, Zc) -> (-R_crank, Zc)
    web_l = (
        cq.Workplane("XZ")
        .workplane(offset=-9.6)
        .center(-R_crank / 2.0, Zc)
        .rect(R_crank + 9.0, 9.4)
        .extrude(2.6)
    )
    # Left crankpin: Y in [1.4, 7.2] (conrod_left rides at Y in [2.7, 6.3])
    pin_l = (
        cq.Workplane("XZ")
        .workplane(offset=-7.2)
        .center(-R_crank, Zc)
        .circle(2.45)
        .extrude(7.2 - 1.4)
    )
    # Center opposed throw bridge web: Y in [0.0, 1.8] connects (-R_crank, Zc) -> (+R_crank, Zc)
    web_mid = (
        cq.Workplane("XZ")
        .workplane(offset=-1.8)
        .center(0.0, Zc)
        .rect(2.0 * R_crank + 7.6, 9.4)
        .extrude(1.8)
    )
    # Right crankpin: Y in [-5.4, 0.2] (conrod_right rides at Y in [-4.3, -0.7])
    pin_r = (
        cq.Workplane("XZ")
        .workplane(offset=-0.2)
        .center(R_crank, Zc)
        .circle(2.45)
        .extrude(0.2 - (-5.4))
    )
    # Right crank web: Y in [-7.6, -5.0] connects (+R_crank, Zc) -> (0, Zc)
    web_r = (
        cq.Workplane("XZ")
        .workplane(offset=-(-5.0))
        .center(R_crank / 2.0, Zc)
        .rect(R_crank + 9.0, 9.4)
        .extrude(2.6)
    )
    # Front main drive shaft: Y in [Y_FLY - 2.5, -5.2] drives gear_crank & flywheel
    front_journal = (
        cq.Workplane("XZ")
        .workplane(offset=-(-5.2))
        .center(0.0, Zc)
        .circle(shaft_r)
        .extrude(-5.2 - (Y_FLY - 2.5))
    )
    crankshaft = (
        rear_journal.union(web_l).union(pin_l).union(web_mid)
        .union(pin_r).union(web_r).union(front_journal)
    )

    # 5. Twin Reciprocating Pistons & Articulated Connecting Rods
    wxL0 = -R_crank - L_rod  # -56.0 mm
    wxR0 = +R_crank + L_rod  # +56.0 mm
    piston_left = build_piston(-1, wxL0, Zc, Y_CYL_L)
    piston_right = build_piston(+1, wxR0, Zc, Y_CYL_R)
    conrod_left = build_conrod(-R_crank, wxL0, Zc, Y_CYL_L, thick=3.6)
    conrod_right = build_conrod(+R_crank, wxR0, Zc, Y_CYL_R, thick=3.6)

    # 6. Four-Gear Precision Involute Geartrain (Y_GEARS = -20)
    gear_crank = involute_gear(
        16, module=2.0, thickness=5.6, bore=2 * bond_r, backlash=0.28,
        phase_deg=0.0, spokes=0, y_center=Y_GEARS,
    ).translate((0.0, 0.0, Zc))

    phi_up = mesh_phase(16, 32, 90.0, 0.0)
    gear_upper = involute_gear(
        32, module=2.0, thickness=5.6, bore=9.6, backlash=0.28,
        phase_deg=phi_up, spokes=6, rim_w=5.2, hub_r=9.2, y_center=Y_GEARS,
    ).translate((0.0, 0.0, Zu))
    # Eccentric accent pin projecting forward on the solid outer rim of gear_upper
    cam_pin = (
        cq.Workplane("XZ")
        .workplane(offset=-(Y_GEARS - 2.0))
        .center(0.0, Zu + 26.5)
        .circle(2.6)
        .extrude(2.6)
    )
    gear_upper = gear_upper.union(cam_pin)

    phi_l = mesh_phase(16, 16, -(180.0 - aux_ang), 0.0)
    gear_left_aux = involute_gear(
        16, module=2.0, thickness=5.6, bore=8.8, backlash=0.28,
        phase_deg=phi_l, spokes=4, rim_w=3.2, hub_r=6.4, y_center=Y_GEARS,
    ).translate((-aux_dx, 0.0, Z_aux))

    phi_r = mesh_phase(16, 16, -aux_ang, 0.0)
    gear_right_aux = involute_gear(
        16, module=2.0, thickness=5.6, bore=8.8, backlash=0.28,
        phase_deg=phi_r, spokes=4, rim_w=3.2, hub_r=6.4, y_center=Y_GEARS,
    ).translate((aux_dx, 0.0, Z_aux))

    # 7. Front Spoked Flywheel & Ergonomic Crank Handle (Y_FLY = -28)
    rim = (
        cq.Workplane("XZ")
        .workplane(offset=-(Y_FLY + 2.5))
        .center(0.0, Zc)
        .circle(26.0)
        .circle(20.0)
        .extrude(5.0)
    )
    hub = (
        cq.Workplane("XZ")
        .workplane(offset=-(Y_FLY + 2.5))
        .center(0.0, Zc)
        .circle(8.2)
        .extrude(5.0)
    )
    flywheel = rim.union(hub)
    for k in range(3):
        ang = k * 120.0
        spoke = (
            cq.Workplane("XZ")
            .workplane(offset=-(Y_FLY + 2.0))
            .center(0.0, Zc)
            .rect(4.6, 44.0)
            .extrude(4.0)
            .rotate((0, Y_FLY, Zc), (0, Y_FLY + 1, Zc), ang)
        )
        flywheel = flywheel.union(spoke)
    fly_bore = (
        cq.Workplane("XZ")
        .workplane(offset=-(Y_FLY + 4.0))
        .center(0.0, Zc)
        .circle(bond_r)
        .extrude(8.0)
    )
    # Through hole at the rim/spoke junction, shoulder seated on the front face.
    handle_axis = (0, Y_FLY + 3, Zc + 23)
    handle_bore = cq.Workplane("XZ", origin=handle_axis).circle(1.7).extrude(6)
    flywheel = flywheel.cut(fly_bore).cut(handle_bore)

    crank_knob = (
        cq.Workplane("XZ")
        .workplane(offset=-(Y_FLY - 2.5))
        .center(0.0, Zc + 23)
        .circle(4.0)
        .extrude(13.0)
        .edges("<Y")
        .chamfer(0.6)
        .union(cq.Workplane("XZ", origin=(0, Y_FLY + 2, Zc + 23)).circle(1.6).extrude(5))
    )

    # 8. Top Oscillating Escapement Rocker Arm (Y_ROCKER = 18.0, clears spine & upper gear!)
    rocker_bar = (
        cq.Workplane("XZ")
        .workplane(offset=-(Y_ROCKER + 2.4))
        .center(0.0, 124.0)
        .rect(64.0, 6.8)
        .extrude(4.8)
    )
    rocker_hub = (
        cq.Workplane("XZ")
        .workplane(offset=-(Y_ROCKER + 2.4))
        .center(0.0, 124.0)
        .circle(6.8)
        .extrude(4.8)
    )
    rocker_l = (
        cq.Workplane("XZ")
        .workplane(offset=-(Y_ROCKER + 2.4))
        .center(-32.0, 124.0)
        .circle(5.2)
        .extrude(4.8)
    )
    rocker_r = (
        cq.Workplane("XZ")
        .workplane(offset=-(Y_ROCKER + 2.4))
        .center(32.0, 124.0)
        .circle(5.2)
        .extrude(4.8)
    )
    rocker_bore = (
        cq.Workplane("XZ")
        .workplane(offset=-(Y_ROCKER + 4.0))
        .center(0.0, 124.0)
        .circle(4.0)
        .extrude(8.0)
    )
    rocker_arm = rocker_bar.union(rocker_hub).union(rocker_l).union(rocker_r).cut(rocker_bore)

    # Register all 21 printable parts with industrial studio palette, flat print orientation & 3D explode vectors
    d.part("crankcase", crankcase, color="#eae6dc", label="Crankcase Frame", explode=(0, 34, 0))
    d.part("cyl_left", cyl_left, color="#25384a", label="Left Cutaway Cylinder", explode=(-36, 0, 0), print_rot=(0, 90, 0))
    d.part("cyl_right", cyl_right, color="#25384a", label="Right Cutaway Cylinder", explode=(36, 0, 0), print_rot=(0, -90, 0))
    d.part("head_left", head_left, color="#d97757", label="Left Cylinder Head", explode=(-64, 0, 0), print_rot=(0, 90, 0))
    d.part("head_right", head_right, color="#d97757", label="Right Cylinder Head", explode=(64, 0, 0), print_rot=(0, -90, 0))

    d.part("crankshaft", crankshaft, color="#e09f3e", label="Twin-Throw Crankshaft", explode=(0, -10, 0))
    d.part("front_bearing", front_bearing, color="#eae6dc", label="Front Bearing Pedestal", explode=(0, -24, 0), print_rot=(90, 0, 0))
    d.part("rear_collar", rear_collar, color="#e09f3e", label="Rear Shaft Retainer", explode=(0, 52, 0), print_rot=(90, 0, 0))
    d.part("piston_left", piston_left, color="#1f8a86", label="Left Boxer Piston", explode=(-46, -8, 12), print_rot=(0, 90, 0))
    d.part("piston_right", piston_right, color="#1f8a86", label="Right Boxer Piston", explode=(46, -8, 12), print_rot=(0, -90, 0))
    d.part("wrist_pin_left", wrist_pin(wxL0, Y_CYL_L, Zc), color="#e09f3e", label="Left Wrist Pin", explode=(-46, -36, 12), print_rot=(90, 0, 0))
    d.part("wrist_pin_right", wrist_pin(wxR0, Y_CYL_R, Zc), color="#e09f3e", label="Right Wrist Pin", explode=(46, -36, 12), print_rot=(90, 0, 0))
    d.part("conrod_left", conrod_left, color="#e5a93c", material="PETG", label="Left Connecting Rod", explode=(-24, -14, 10), print_rot=(90, 0, 0))
    d.part("conrod_right", conrod_right, color="#e5a93c", material="PETG", label="Right Connecting Rod", explode=(24, -14, 10), print_rot=(90, 0, 0))

    d.part("gear_crank", gear_crank, color="#d97757", label="16T Crank Drive Gear", explode=(0, -32, 0), print_rot=(90, 0, 0))
    d.part("gear_upper", gear_upper, color="#1f7a7a", label="32T Upper Reduction Gear", explode=(0, -32, 24), print_rot=(-90, 0, 0))
    d.part("gear_left_aux", gear_left_aux, color="#e09f3e", label="16T Left Timing Gear", explode=(-20, -32, -14), print_rot=(90, 0, 0))
    d.part("gear_right_aux", gear_right_aux, color="#e09f3e", label="16T Right Timing Gear", explode=(20, -32, -14), print_rot=(90, 0, 0))

    d.part("flywheel", flywheel, color="#f2efe8", label="Spoked Flywheel", explode=(0, -54, 0), print_rot=(90, 0, 0))
    d.part("crank_knob", crank_knob, color="#d97757", label="Flywheel Crank Handle", explode=(0, -68, 8), print_rot=(90, 0, 0))
    d.part("rocker_arm", rocker_arm, color="#c8503c", label="Top Escapement Rocker", explode=(0, -6, 36), print_rot=(90, 0, 0))

    for part in ("flywheel", "gear_crank", "rear_collar"):
        d.clearance(part, "crankshaft", 0.09, maximum=0.11, label=f"{part} shaft epoxy gap")
    for part in ("crankcase", "front_bearing"):
        d.clearance(part, "crankshaft", 0.19, maximum=0.21, label=f"{part} journal running gap")
    d.clearance("rear_collar", "crankcase", 0.39, maximum=0.41, label="Rear end float")
    d.clearance("crank_knob", "flywheel", 0, maximum=0.001, label="Knob shoulder seated")

    # Motion Definition: 2 crank turns (+720 deg) = 1 full cycle of the 32T upper gear
    d.drive("Crankshaft", span=720, unit="°", seconds=4.5, loop=True)

    d.move("crankshaft", degrees=720, axis=(0, 1, 0), pivot=(0.0, 0.0, Zc))
    d.move("rear_collar", degrees=720, axis=(0, 1, 0), pivot=(0.0, 0.0, Zc))
    d.move("gear_crank", degrees=720, axis=(0, 1, 0), pivot=(0.0, Y_GEARS, Zc))
    d.move("flywheel", degrees=720, axis=(0, 1, 0), pivot=(0.0, Y_FLY, Zc))
    d.move("crank_knob", degrees=720, axis=(0, 1, 0), pivot=(0.0, Y_FLY, Zc))

    d.move("gear_upper", degrees=-360, axis=(0, 1, 0), pivot=(0.0, Y_GEARS, Zu))
    d.move("gear_left_aux", degrees=-720, axis=(0, 1, 0), pivot=(-aux_dx, Y_GEARS, Z_aux))
    d.move("gear_right_aux", degrees=-720, axis=(0, 1, 0), pivot=(aux_dx, Y_GEARS, Z_aux))

    # Exact slider-crank & oscillating rocker kinematics (73 keyframes over 720 deg)
    N = 72
    f_pis_l, f_pis_r = [], []
    f_rod_l, f_rod_r = [], []
    f_rocker = []
    for i in range(N + 1):
        t = i / N
        th = 4.0 * math.pi * t
        s = math.sin(th)
        c = math.cos(th)
        root = math.sqrt(L_rod * L_rod - (R_crank * s) ** 2)

        cxL = -R_crank * c
        czL = Zc + R_crank * s
        wxL = cxL - root
        dx_pis_l = wxL - wxL0
        phi_l_deg = -math.degrees(math.asin((R_crank * s) / L_rod))
        f_pis_l.append((t, 0.0, dx_pis_l, 0.0, 0.0))
        f_rod_l.append((t, phi_l_deg, cxL - (-R_crank), 0.0, czL - Zc))

        cxR = R_crank * c
        czR = Zc - R_crank * s
        wxR = cxR + root
        dx_pis_r = wxR - wxR0
        phi_r_deg = -math.degrees(math.asin((R_crank * s) / L_rod))
        f_pis_r.append((t, 0.0, dx_pis_r, 0.0, 0.0))
        f_rod_r.append((t, phi_r_deg, cxR - R_crank, 0.0, czR - Zc))

        rock_deg = 16.0 * math.sin(2.0 * math.pi * t)
        f_rocker.append((t, rock_deg, 0.0, 0.0, 0.0))

    d.track("piston_left", f_pis_l, axis=(0, 1, 0), pivot=(wxL0, Y_CYL_L, Zc))
    d.track("piston_right", f_pis_r, axis=(0, 1, 0), pivot=(wxR0, Y_CYL_R, Zc))
    d.track("wrist_pin_left", f_pis_l, axis=(0, 1, 0), pivot=(wxL0, Y_CYL_L, Zc))
    d.track("wrist_pin_right", f_pis_r, axis=(0, 1, 0), pivot=(wxR0, Y_CYL_R, Zc))
    d.track("conrod_left", f_rod_l, axis=(0, 1, 0), pivot=(-R_crank, Y_CYL_L, Zc))
    d.track("conrod_right", f_rod_r, axis=(0, 1, 0), pivot=(R_crank, Y_CYL_R, Zc))
    d.track("rocker_arm", f_rocker, axis=(0, 1, 0), pivot=(0.0, Y_ROCKER, 124.0))

    # Real 3D Tetrahedral FEA Study on the Twin-Throw Crankshaft under 6.5 N hand-crank load
    d.stress(
        "crankshaft",
        fixed="+y",
        loaded="-y",
        force=(0.0, 0.0, -6.5),
        young=2800.0,
        poisson=0.35,
        size=2.2,
        label="Crankshaft Bending",
    )

    # Assembly Steps for Build it tab
    d.supplies = ["Epoxy suitable for the printed parts.", "0.4, 0.6 and 0.9 mm spacers."]
    d.step(
        "Print both rods flat in PETG (no supports needed). Remove slicer supports from the crankcase, cylinders, pistons, crankshaft, and flywheel, then dry-fit the journals.",
        "crankcase", "crankshaft", "conrod_left", "conrod_right",
    )
    d.step(
        "Seat each small eye in its piston clevis. Center the wrist pin through both cheeks and the eye. Bond only the recessed pin ends, keeping the joint free.",
        "piston_left", "piston_right", "wrist_pin_left", "wrist_pin_right", "conrod_left", "conrod_right",
    )
    d.step(
        "Check both Ø9.8 bearings turn freely on the Ø9.4 shaft. Insert the rear journal from the front. Slide the pedestal onto the front journal and epoxy its foot to the base, centered with 0.4 mm between each web and its bearing. Keep the shaft free. Epoxy the rear collar flush to the shaft tip only, leaving a 0.4 mm gap to the spine. Let cure.",
        "crankcase", "crankshaft", "front_bearing", "rear_collar",
    )
    d.step(
        "Turn the throws horizontal and press the open rod ends inward from opposite sides onto the Ø4.9 crankpins between the webs. Check free rotation.",
        "crankcase", "crankshaft", "conrod_left", "conrod_right",
    )
    d.step(
        "Slide the barrels over the pistons with windows forward. Shim the 0.9 mm cradle gaps to center the bores at Z=58 mm, left Y=4.5 and right Y=-2.5. Turn a full cycle, then epoxy the cradles and align and bond the heads with 0.6 mm spacers. Keep glue out of bores.",
        "crankcase", "cyl_left", "cyl_right", "head_left", "head_right",
    )
    d.step(
        "Dry-fit the four gears in mesh. Epoxy the Ø9.6 drive gear bore to the Ø9.4 shaft with a removable 0.6 mm shim against the front bearing. Keep the other three gears free on their posts. Remove the shim after curing.",
        "gear_crank", "gear_upper", "gear_left_aux", "gear_right_aux",
    )
    d.step(
        "Mount the rocker on its post. It moves independently by hand. Epoxy the Ø3.2 handle pin into the Ø3.4 rim hole with the shoulder seated. Epoxy the Ø9.6 flywheel bore to the Ø9.4 shaft flush with the front tip. Let cure before turning by hand.",
        "rocker_arm", "flywheel", "crank_knob",
    )
