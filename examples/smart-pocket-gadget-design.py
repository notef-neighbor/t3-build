"""T3 Pocket Controller: 86 x 60 x 20 mm handheld with touchscreen, three keys, status light and dial.

Everything is stacked from below into the upside-down top shell, then four M3 screws from the top clamp
top shell, circuit board and bottom shell together. x: width, y: depth, z: up. The screen faces +z.
"""

import cadquery as cq

# Shells
WIDTH, DEPTH, HEIGHT = 86.0, 60.0, 20.0
WALL, CORNER, FLOOR, ROOF = 2.4, 8.0, 2.2, 2.0
SPLIT = 15.0  # height of the seam
LIP, LIP_HEIGHT, LIP_GAP = 0.95, 1.5, 0.2
IN_W, IN_D = WIDTH - 2 * WALL, DEPTH - 2 * WALL

# Screws: M3 x 8 cap screws that cut their thread into the posts of the bottom shell
POST_X, POST_Y, POST_R = 37.2, 24.2, 3.0
POST_TOP, SEAT = SPLIT - 0.1, 16.8
POSTS = [(sx * POST_X, sy * POST_Y) for sx in (-1, 1) for sy in (-1, 1)]
PILOT_R, SCREW_LENGTH = 1.275, 8.0

# Circuit board
PCB_Z, PCB_T = 7.4, 1.6
POST_GAP = 0.35  # air between board and posts, per side
PCB_TOP = PCB_Z + PCB_T
PCB_W, PCB_D = IN_W - 0.8, IN_D - 0.8

# 2.4 inch IPS panel (outline of the bare panel) and its cover glass. 44 mm show 288 x 192 of its
# 320 x 240 pixels: the 240 x 160 picture of the firmware, enlarged 1.2 times.
PANEL = (60.26, 42.72, 3.2)
SCREEN_X, SCREEN_Y = -2.35, 5.84
GLASS_W, GLASS_D = 44.0, 44.0 / 1.5
PANEL_TOP = HEIGHT - ROOF - 0.2  # 0.2 mm of double-sided tape under the roof
GLASS_TOP = 19.4

# Controls
KEY_Y = -21.5
KEYS = {"btn_a": -21.0, "btn_b": SCREEN_X, "btn_action": 16.0}
KEY_W, KEY_D, KEY_R, ROUND_R = 14.0, 8.0, 2.0, 4.6
RIM, RIM_BOTTOM, RIM_TOP, KEY_TOP = 0.9, 15.5, HEIGHT - ROOF - 0.1, 21.2
# Ribs between the keys: top shell, board and bottom shell stand on each other there. They carry a load on
# the narrow front of the top shell and keep the board from bending under a key.
RIBS, RIB_W, RIB_Y0, RIB_Y1 = (-11.67, 7.82), 1.8, -27.2, -16.3
PLUNGER_TOP = PCB_TOP + 5.0  # 6 x 6 x 5 mm tactile switch
RIGHT_X = 34.1
LED_Y, LED_R, LED_BASE_R = -9.5, 2.0, 3.2
DIAL_Y, SHAFT_R, SHAFT_FLAT, SHAFT_TOP = SCREEN_Y, 3.0, 1.5, 26.9
BUSHING_TOP, KNOB_BOTTOM, KNOB_TOP = 20.5, 20.7, 28.7
USB_Z, USB_RECESS, USB_GAP = PCB_TOP + 1.6, 1.5, 0.25

BATTERY = (48.0, 30.0, 4.0)  # LiPo 403048
BATTERY_X, BATTERY_Y, POCKET = -6.0, 4.0, 0.6

FLAT = (True, True, False)


def block(w, d, z0, z1, x=0.0, y=0.0, r=0.0):
    """Upright box from z0 to z1, centered on x, y, with rounded vertical edges."""
    body = cq.Workplane("XY", origin=(x, y, z0)).box(w, d, z1 - z0, centered=FLAT)
    return body.edges("|Z").fillet(r) if r else body


def rod(r, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY", origin=(x, y, z0)).circle(r).extrude(z1 - z0)


def rods(points, r, z0, z1):
    return cq.Workplane("XY", origin=(0, 0, z0)).pushPoints(points).circle(r).extrude(z1 - z0)


def d_rod(r, flat, z0, z1):
    """Round rod at the dial with one flat side."""
    cut = block(4 * r, 2 * r, z0 - 1, z1 + 1, RIGHT_X, DIAL_Y + flat + r)
    return rod(r, z0, z1, RIGHT_X, DIAL_Y).cut(cut)


def make_bottom():
    body = block(WIDTH, DEPTH, 0, SPLIT, r=CORNER).faces("<Z").edges().chamfer(1.6)
    body = body.cut(block(IN_W, IN_D, FLOOR, SPLIT + 1, r=CORNER - WALL))
    lip = block(IN_W + 2 * LIP, IN_D + 2 * LIP, SPLIT - 0.5, SPLIT + LIP_HEIGHT, r=CORNER - WALL + LIP)
    body = body.union(lip.cut(block(IN_W, IN_D, 0, HEIGHT, r=CORNER - WALL)))
    body = body.union(rods(POSTS, 4.2, FLOOR - 0.2, PCB_Z)).union(rods(POSTS, POST_R, PCB_Z - 1, POST_TOP))
    body = body.cut(rods(POSTS, PILOT_R, PCB_Z, POST_TOP + 1))
    for x in RIBS:
        body = body.union(block(RIB_W + 0.6, IN_D / 2 + 1 + RIB_Y1, FLOOR - 0.2, PCB_Z, x, (RIB_Y1 - IN_D / 2 - 1) / 2))
    # Battery pocket: sunk into the floor, with a low rim
    w, d = BATTERY[0] + 1, BATTERY[1] + 1
    body = body.union(block(w + 2.4, d + 2.4, FLOOR - 0.2, FLOOR + 2.4, BATTERY_X, BATTERY_Y, r=2))
    body = body.cut(block(w, d, FLOOR - POCKET, FLOOR + 5, BATTERY_X, BATTERY_Y, r=1))
    # USB-C: opening for the connector, recess outside for the grip of the plug
    side = cq.Workplane("YZ", origin=(-WIDTH / 2 - 1, 0, USB_Z))
    # Two shallow steps instead of a deep one, because each ceiling prints as a ledge without support
    for w, h, deep in ((13.6, 7.8, USB_RECESS / 2), (13.0, 7.2, USB_RECESS), (9.8, 3.9, WALL + 0.5)):
        body = body.cut(side.slot2D(w, h).extrude(1 + deep))
    return body


def make_top(key_gap):
    body = block(WIDTH, DEPTH, SPLIT, HEIGHT, r=CORNER).faces(">Z").edges().chamfer(1.2)
    body = body.cut(block(IN_W, IN_D, SPLIT - 1, HEIGHT - ROOF, r=CORNER - WALL))
    wide = 2 * (LIP + LIP_GAP)
    rebate = SPLIT + LIP_HEIGHT + 0.2
    body = body.cut(block(IN_W + wide, IN_D + wide, SPLIT - 1, rebate, r=CORNER - WALL + wide / 2))
    # Screw columns. Below the rebate they stay inside the bottom shell. They end on the board and hold it.
    column = rods(POSTS, 4.4, PCB_TOP + 0.05, HEIGHT - ROOF + 0.2)
    room = block(IN_W - 0.6, IN_D - 0.6, 0, HEIGHT, r=CORNER - WALL - 0.3)
    room = room.union(block(WIDTH - 2, DEPTH - 2, rebate, HEIGHT, r=CORNER - 1))
    body = body.union(column.intersect(room))
    body = body.cut(rods(POSTS, POST_R + 0.25, PCB_TOP - 1, SPLIT))
    body = body.cut(rods(POSTS, 1.72, SPLIT - 1, HEIGHT + 1)).cut(rods(POSTS, 2.9, SEAT, HEIGHT + 1))
    for x in RIBS:
        body = body.union(
            block(RIB_W, RIB_Y1 - RIB_Y0, PCB_TOP + 0.05, HEIGHT - ROOF + 0.2, x, (RIB_Y0 + RIB_Y1) / 2)
        )
    # Fences that center the panel
    x0, x1 = SCREEN_X - PANEL[0] / 2 - 0.3, SCREEN_X + PANEL[0] / 2 + 0.3
    y0 = SCREEN_Y - PANEL[1] / 2 - 0.3
    low, high = HEIGHT - ROOF - 2, HEIGHT - ROOF + 0.2
    for w, d, x, y in (
        (1.2, 26, x0 - 0.6, 2),
        (1.2, 26, x1 + 0.6, 2),
        (2.0, 1.6, -30.6, y0 - 0.8),
        (4.0, 1.6, 25.0, y0 - 0.8),
    ):
        body = body.union(block(w, d, low, high, x, y))
    # Window with a 45 degree bevel
    w, d = GLASS_W + 0.7, GLASS_D + 0.7
    body = body.cut(block(w, d, SPLIT, HEIGHT + 1, SCREEN_X, SCREEN_Y))
    bevel = cq.Workplane("XY", origin=(SCREEN_X, SCREEN_Y, HEIGHT)).rect(w + 2.4, d + 2.4).extrude(-1.2, taper=45)
    body = body.cut(bevel)
    for key in ("btn_a", "btn_b"):
        hole = block(KEY_W + 2 * key_gap, KEY_D + 2 * key_gap, SPLIT, HEIGHT + 1, KEYS[key], KEY_Y, KEY_R + key_gap)
        body = body.cut(hole)
    body = body.cut(rod(ROUND_R + key_gap, SPLIT, HEIGHT + 1, KEYS["btn_action"], KEY_Y))
    body = body.cut(rod(LED_R + 0.2, SPLIT, HEIGHT + 1, RIGHT_X, LED_Y))
    body = body.cut(rod(3.9, SPLIT, HEIGHT + 1, RIGHT_X, DIAL_Y))
    sound = [(30.6, 15.6 + 2.6 * i) for i in range(4)]
    return body.cut(rods(sound, 0.8, SPLIT, HEIGHT + 1))


def make_board():
    board = block(PCB_W, PCB_D, PCB_Z, PCB_TOP, r=2)
    # Open notches around the posts, with air on the inner side
    notch = POST_R + POST_GAP
    board = board.cut(rods(POSTS, notch, PCB_Z - 1, PCB_TOP + 1))
    for x, y in POSTS:
        sx, sy = (1 if x > 0 else -1), (1 if y > 0 else -1)
        for w, d, cx, cy in ((8, 8 + notch, 4, 4 - notch / 2), (8 + notch, 8, 4 - notch / 2, 4)):
            board = board.cut(block(w, d, PCB_Z - 1, PCB_TOP + 1, x + sx * cx, y + sy * cy))

    def chip(w, d, h, x, y, r=0.0):
        return block(w, d, PCB_TOP - 0.1, PCB_TOP + h, x, y, r)

    def row(w, d, h, points):
        return (
            cq.Workplane("XY", origin=(0, 0, PCB_TOP - 0.1))
            .pushPoints(points)
            .rect(w, d)
            .extrude(h + 0.1)
        )

    parts = [
        chip(15.4, 20.5, 0.8, -12, 9),  # Wi-Fi module and its shield
        chip(14.0, 15.0, 2.4, -12, 7),
        chip(5.0, 5.0, 0.9, -26, 14),  # charger
        chip(4.0, 4.0, 2.0, -26, 7, 0.6),  # inductor
        chip(6.5, 3.5, 1.6, -26, -9),  # 3.3 V regulator
        chip(18.0, 4.0, 1.2, 10, 15),  # flat cable of the panel
        chip(6.0, 5.0, 1.6, 8, 2),  # motor driver
        chip(3.2, 2.8, 0.7, RIGHT_X, LED_Y),  # RGB light under the lens
        rod(4.5, PCB_TOP - 0.1, PCB_TOP + 3, 26, 19),  # buzzer
        row(1.6, 0.8, 0.8, [(x, y) for x in (0, 3, 6) for y in (-5, -8, 9)]),
        row(0.8, 1.6, 0.6, [(-31 + 2.2 * i, 19.5) for i in range(5)]),
        row(6.2, 6.2, 3.5, [(x, KEY_Y) for x in KEYS.values()]),
        rods([(x, KEY_Y) for x in KEYS.values()], 1.7, PCB_TOP, PLUNGER_TOP),
        chip(12, 12, 6.5, RIGHT_X, DIAL_Y, 0.6),  # encoder: body, bushing, pins
        rod(3.5, PCB_TOP, BUSHING_TOP, RIGHT_X, DIAL_Y),
        rods([(RIGHT_X + 2.5 * i, DIAL_Y - 5) for i in (-1, 0, 1)], 0.45, PCB_Z - 1.8, PCB_TOP),
        block(7.0, 4.5, PCB_Z - 3.4, PCB_Z + 0.1, 24, -13),  # battery socket, on the underside
    ]
    usb = cq.Workplane("YZ", origin=(-IN_W / 2 + USB_GAP, 0, USB_Z)).rect(9.0, 3.2).extrude(7.35)
    parts.append(usb.edges("|X").fillet(1.3))
    parts.append(block(7.35, 6, PCB_TOP - 0.1, PCB_TOP + 0.5, -IN_W / 2 + USB_GAP + 7.35 / 2, 0))
    for part in parts:
        board = board.union(part)
    return board.cut(rod(SHAFT_R + 0.2, PCB_TOP + 1, BUSHING_TOP + 1, RIGHT_X, DIAL_Y))


def make_key(key):
    x = KEYS[key]
    if key == "btn_action":
        body = rod(ROUND_R, RIM_BOTTOM, KEY_TOP, x, KEY_Y).faces(">Z").edges().chamfer(0.6)
        body = body.union(rod(ROUND_R + RIM, RIM_BOTTOM, RIM_TOP, x, KEY_Y))
        ring = rod(2.4, KEY_TOP - 0.4, KEY_TOP + 1, x, KEY_Y).cut(rod(1.5, 0, 30, x, KEY_Y))
        return body.cut(ring)
    body = block(KEY_W, KEY_D, RIM_BOTTOM, KEY_TOP, x, KEY_Y, KEY_R).faces(">Z").edges().chamfer(0.6)
    body = body.union(block(KEY_W + 2 * RIM, KEY_D + 2 * RIM, RIM_BOTTOM, RIM_TOP, x, KEY_Y, KEY_R + RIM))
    way = -1 if key == "btn_a" else 1
    arrow = cq.Workplane("XY", origin=(x, KEY_Y, KEY_TOP - 0.4))
    arrow = arrow.polyline([(1.6 * way, 0), (-1.2 * way, 2), (-1.2 * way, -2)]).close().extrude(1)
    return body.cut(arrow)


def make_knob(fit):
    body = rod(8.5, KNOB_BOTTOM, KNOB_TOP, RIGHT_X, DIAL_Y).faces(">Z").edges().chamfer(0.9)
    grooves = cq.Workplane("XY", origin=(RIGHT_X, DIAL_Y, KNOB_BOTTOM - 1)).polarArray(8.8, 0, 360, 24)
    body = body.cut(grooves.circle(0.75).extrude(20))
    body = body.cut(block(1.4, 4.2, KNOB_TOP - 0.6, KNOB_TOP + 1, RIGHT_X, DIAL_Y + 5))
    return body.cut(d_rod(SHAFT_R + fit, SHAFT_FLAT + fit, KNOB_BOTTOM - 1, SHAFT_TOP + 0.3))


def make_screw(x, y):
    body = rod(2.75, SEAT, SEAT + 3, x, y).union(rod(1.5, SPLIT, SEAT, x, y))
    body = body.union(rod(1.25, SEAT - SCREW_LENGTH, SPLIT, x, y))
    socket = cq.Workplane("XY", origin=(x, y, SEAT + 1.5)).polygon(6, 2.5 / 0.8660254).extrude(3)
    return body.cut(socket)


def build(d):
    d.title = "T3 Pocket Controller"
    d.summary = (
        "Palm-sized 86 × 60 × 20 mm controller with a 44 × 29.3 mm touchscreen window, three captive keys, "
        "a status light, a rotary dial on a D-shaft, USB-C and a 600 mAh battery. Four M3 screws."
    )
    d.lang = "en"
    key_gap = d.param("key_gap", 0.35, 0.25, 0.45, label="Gap around the keys, per side", step=0.05)
    knob_fit = d.param("knob_fit", 0.2, 0.1, 0.3, label="Gap between dial and D-shaft, per side", step=0.05)

    d.part("case_bottom", make_bottom(), label="Bottom shell", color="#222428", explode=(0, 0, -34),
           roughness=0.82, metallic=0.0, note="Obsidian matte PLA. Print as placed.")  # fmt: skip
    battery = block(*BATTERY[:2], FLOOR - POCKET, FLOOR - POCKET + BATTERY[2], BATTERY_X, BATTERY_Y, r=1.5)
    d.part("battery", battery, label="LiPo battery 403048", color="#b9bec4", process="buy",
           explode=(0, 0, -20), roughness=0.35, metallic=0.5, note="Protected 3.7 V cell, 4 × 30 × 48 mm.")  # fmt: skip
    d.part("pcb_board", make_board(), label="Circuit board, assembled", color="#1b6e49", process="buy",
           roughness=0.38, note="Switches, encoder, USB-C, buzzer and RGB light are soldered on.")  # fmt: skip
    d.part("encoder_shaft", d_rod(SHAFT_R, SHAFT_FLAT, BUSHING_TOP - 0.3, SHAFT_TOP).union(
               rod(SHAFT_R, PCB_TOP + 1.2, BUSHING_TOP - 0.3, RIGHT_X, DIAL_Y)),
           label="Encoder D-shaft", color="#c9ced3", process="buy", roughness=0.25, metallic=0.9,
           note="Belongs to the encoder. 6 mm, 4.5 mm across the flat.")  # fmt: skip
    # The viewer maps the live picture to the bounds of this part, so it is the visible glass only.
    glass = block(GLASS_W, GLASS_D, PANEL_TOP, GLASS_TOP, SCREEN_X, SCREEN_Y)
    d.part("tft_screen", glass, label="2.4\" touchscreen glass", color="#0c0e11", process="buy",
           explode=(0, 0, 26), roughness=0.12, metallic=0.1, note="44.0 × 29.33 mm, bonded to the panel.")  # fmt: skip
    panel = block(PANEL[0], PANEL[1], PANEL_TOP - PANEL[2], PANEL_TOP, SCREEN_X, SCREEN_Y, r=0.8)
    d.part("panel_module", panel, label="2.4\" IPS touch panel", color="#15181c", process="buy",
           explode=(0, 0, 26), roughness=0.5, note="320 × 240 pixels, capacitive touch.")  # fmt: skip
    d.part("btn_a", make_key("btn_a"), label="Key A, back", color="#4a4f57", explode=(0, 0, 30), roughness=0.7)
    d.part("btn_b", make_key("btn_b"), label="Key B, next", color="#4a4f57", explode=(0, 0, 30), roughness=0.7)
    d.part("btn_action", make_key("btn_action"), label="Action key", color="#d97757", explode=(0, 0, 30),
           roughness=0.6)  # fmt: skip
    lens = rod(LED_BASE_R, PCB_TOP + 1.0, RIM_TOP, RIGHT_X, LED_Y)
    lens = lens.union(rod(LED_R, RIM_TOP - 0.5, HEIGHT + 0.3, RIGHT_X, LED_Y).faces(">Z").edges().chamfer(0.3))
    d.part("led_status", lens, label="Status light lens", color="#dff3ee", explode=(0, 0, 30), roughness=0.2,
           note="Translucent PLA. It carries the light from the board to the top.")  # fmt: skip
    d.part("case_top", make_top(key_gap), label="Top shell", color="#ece9e0", explode=(0, 0, 50),
           print_rot=(180, 0, 0), roughness=0.85, metallic=0.0, note="Alabaster matte PLA, face down.")  # fmt: skip
    d.part("dial_knob", make_knob(knob_fit), label="Dial", color="#c8623f", explode=(0, 0, 66),
           print_rot=(180, 0, 0), roughness=0.6)  # fmt: skip
    screws = {f"screw_{i}": at for i, at in enumerate(POSTS, 1)}
    for key, (x, y) in screws.items():
        d.part(key, make_screw(x, y), label="Screw M3 × 8", color="#9aa0a6", process="buy",
               explode=(0, 0, 78), roughness=0.3, metallic=0.85)  # fmt: skip

    # Fits and rooms that the collision check cannot name
    d.check("Air between board and screw posts, per side", POST_GAP, minimum=0.3)
    d.check("Rim that keeps a key inside", RIM - key_gap, minimum=0.4)
    left, middle, right = KEYS["btn_a"], KEYS["btn_b"], KEYS["btn_action"]
    d.check("Air between key rims and the ribs, per side", min(
        RIBS[0] - left - KEY_W / 2, middle - KEY_W / 2 - RIBS[0],
        RIBS[1] - middle - KEY_W / 2, right - ROUND_R - RIBS[1]) - RIM - RIB_W / 2, minimum=0.45)  # fmt: skip
    d.check("Key travel until it is flush with the shell", KEY_TOP - HEIGHT, minimum=1.0)
    d.check("Room under a key at full travel", RIM_BOTTOM - 1.0 - PLUNGER_TOP, minimum=0.4)
    d.check("Screw thread inside the post", POST_TOP - (SEAT - SCREW_LENGTH), minimum=6)
    d.check("Plastic around the pilot hole", POST_R - PILOT_R, minimum=1.6)
    d.check("Room above the battery", PCB_Z - (FLOOR - POCKET + BATTERY[2]), minimum=1.0)
    d.check("Glass below the rim of the shell", HEIGHT - GLASS_TOP, minimum=0.3)
    d.check("Plug face to USB-C connector", WALL - USB_RECESS + USB_GAP, maximum=1.2)
    d.clearance("dial_knob", "encoder_shaft", knob_fit - 0.01, label="Dial on the D-shaft", maximum=0.31)
    d.clearance("dial_knob", "case_top", 0.5, label="Dial above the shell")
    d.clearance("tft_screen", "case_top", 0.3, label="Glass in the window")
    d.clearance("panel_module", "pcb_board", 0.25, label="Panel to circuit board")
    d.clearance("panel_module", "case_bottom", 0.3, label="Panel to bottom shell")
    for key in KEYS:
        d.clearance(key, "panel_module", 0.4, label=f"{d.parts[key].label} to panel")
        d.clearance(key, "case_bottom", 0.4, label=f"{d.parts[key].label} to bottom shell")
    d.clearance("battery", "pcb_board", 1.0, label="Battery to circuit board")

    d.drive("Turn the dial", 360, seconds=4, loop=True, samples=25)
    for key in ("dial_knob", "encoder_shaft"):
        d.move(key, axis=(0, 0, 1), pivot=(RIGHT_X, DIAL_Y, 0), degrees=360)

    press = d.scenario("Press the keys", 1.0, unit="mm", seconds=1, samples=11,
                       description="All three keys go down 1.0 mm.")  # fmt: skip
    for key in KEYS:
        press.move(key, slide=(0, 0, -1.0))

    apart = d.scenario("Take it apart", seconds=8, samples=81,
                       description="Screws, dial, top shell with keys and screen, board, battery.")  # fmt: skip
    for key in screws:
        apart.track(key, [[0, 0, 0, 0, 0], [0.2, 0, 0, 0, 90], [1, 0, 0, 0, 90]])
    apart.track("dial_knob", [[0, 0, 0, 0, 0], [0.2, 0, 0, 0, 0], [0.4, 0, 0, 0, 70], [1, 0, 0, 0, 70]])
    for key in ("case_top", "tft_screen", "panel_module", "led_status", *KEYS):
        apart.track(key, [[0, 0, 0, 0, 0], [0.4, 0, 0, 0, 0], [0.65, 0, 0, 0, 45], [1, 0, 0, 0, 45]])
    for key in ("pcb_board", "encoder_shaft"):
        apart.track(key, [[0, 0, 0, 0, 0], [0.65, 0, 0, 0, 0], [0.85, 0, 0, 0, 22], [1, 0, 0, 0, 22]])
    apart.track("battery", [[0, 0, 0, 0, 0], [0.85, 0, 0, 0, 0], [1, 0, 0, 0, 10]])

    # Pressed in a pocket: 15 N on the bridge between window and keys, held where screw columns and ribs stand on the board.
    d.stress("case_top", fixed="-z",
             loaded=["+z", [SCREEN_X - 24, -16.6, HEIGHT - 0.01], [SCREEN_X + 24, -10.4, HEIGHT + 0.01]],
             force=(0, 0, -15), young=2300, poisson=0.35, size=2.6,
             label="Pocket load 15 N")  # fmt: skip

    d.print_setup("case_bottom", walls=3, infill=20, layer=0.2)
    d.print_setup("case_top", walls=4, infill=30, layer=0.16)
    for key in KEYS:
        d.print_setup(key, walls=3, infill=40, layer=0.12)
    d.print_setup("led_status", walls=4, infill=100, layer=0.12)
    d.print_setup("dial_knob", walls=3, infill=30, layer=0.16)

    d.step("Print the seven parts on one plate without supports: the top shell and the dial face down, the rest "
           "as placed. Check that all three keys slide freely in the top shell.",
           "case_bottom", "case_top", "btn_a", "btn_b", "btn_action", "led_status", "dial_knob")  # fmt: skip
    d.step("Lay the top shell face down on a soft cloth. Drop key A, key B, the action key and the light lens "
           "into their openings from behind. Their rims stop them from falling through. Seen from behind, "
           "key A is on the right.",
           "case_top", "btn_a", "btn_b", "btn_action", "led_status")  # fmt: skip
    d.step("Stick 0.2 mm double-sided tape around the glass on the front of the panel. Lower the panel between "
           "the fences, with the glass in the window, and press the edges for 10 seconds.",
           "case_top", "panel_module", "tft_screen")  # fmt: skip
    d.step("Stick one soft 4 mm foam dot, 1.5 mm thick, on the back of each key. The dots take up the play "
           "above the switches.", "btn_a", "btn_b", "btn_action")  # fmt: skip
    d.step("Stick the battery into the pocket of the bottom shell with its cable toward the dial side. "
           "Do not plug it in yet.", "case_bottom", "battery")  # fmt: skip
    d.step("Shorten the encoder shaft to 11.4 mm above the encoder body and deburr it. Plug the flat cable of "
           "the panel into the board. Turn the board over and lay it into the top shell, so that the "
           "encoder goes through its hole and the notches in the corners fit the four screw columns.",
           "pcb_board", "encoder_shaft", "case_top", "panel_module")  # fmt: skip
    d.step("Check the polarity and plug the battery into the socket on the underside of the board. Lower the bottom "
           "shell over it. The four posts slide into the screw columns and the lip goes into the top shell. "
           "No cable may lie on a post.", "case_bottom", "battery", "pcb_board", "case_top")  # fmt: skip
    d.step("Hold both shells together and turn the controller over. Drive the four M3 × 8 screws in crosswise "
           "with a 2.5 mm hex key until the seam closes. They cut their own thread, so stop when they are snug.",
           *screws, "case_top", "case_bottom")  # fmt: skip
    d.step("Line up the flat sides and push the dial onto the shaft until it stops. If it is loose, put a "
           "drop of removable glue into its bore. Test the dial, the three keys and USB-C.",
           "dial_knob", "encoder_shaft")  # fmt: skip

    d.supplies = [
        "4 × M3 × 8 mm socket head cap screw, ISO 4762",
        "1 × 2.4 inch IPS panel, 320 × 240 pixels, SPI, capacitive touch, outline about 60.3 × 42.7 mm, at most "
        "3.2 mm thick, with a bonded 44.0 × 29.3 × 1.6 mm cover glass",
        "1 × assembled circuit board, 80.4 × 54.4 × 1.6 mm, with 3 tactile switches 6 × 6 × 5 mm, an "
        "EC11 encoder with 6 mm D-shaft, USB-C, buzzer and RGB light",
        "1 × protected LiPo battery 403048, 3.7 V, about 600 mAh, with plug",
        "3 × soft self-adhesive foam dot, 4 mm wide, 1.5 mm thick",
        "Double-sided tape, 0.2 mm thick, for panel and battery",
    ]
    d.notes = [
        "Assumed, please measure before you print: outline and thickness of the panel, size of the battery, "
        "height of the encoder body (6.5 mm) and of the switches (5 mm).",
        "The circuit board is a model of size and position for the case, not a manufacturing file.",
        "The strength study assumes solid, even PLA (E = 2300 MPa). It ignores layers, impact and creep, and "
        "it takes the board under the columns and ribs as rigid. The support by the rim of the bottom shell is "
        "left out.",
        "Charge the battery only with a protected cell and a charger chip set for its capacity.",
    ]
    d.view = [0.42, -1.05, 1.25]
