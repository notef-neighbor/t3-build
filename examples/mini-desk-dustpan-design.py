"""Scandinavian Mini Desk Dustpan & Brush — everyday cleaning tool built in T3 Build.

Tapered scoop pan with comfortable ergonomic handle and replaceable brush insert.
x: width, y: length (scoop at -y, handle at +y), z: up.
"""
from __future__ import annotations

import cadquery as cq

PAN_W, PAN_L, PAN_H, WALL = 104.0, 88.0, 22.0, 2.4


def make_dustpan():
    # Main scoop body with tapered front lip
    outer = cq.Workplane("XY", origin=(0, -18, 0)).box(PAN_W, PAN_L, PAN_H, centered=(True, True, False)).edges("|Z").fillet(8.0)
    # Hollow interior open toward -y (front)
    inner = cq.Workplane("XY", origin=(0, -24, WALL)).box(PAN_W - 2 * WALL, PAN_L + 10, PAN_H + 4, centered=(True, True, False)).edges("|Z").fillet(6.0)
    pan = outer.cut(inner)
    # Sloped side profile cut so front lip tapers down to thin scraping edge
    wedge = (
        cq.Workplane("YZ", origin=(-PAN_W / 2 - 2, 0, 0))
        .polyline([(-66, 2.8), (-66, PAN_H + 6), (18, PAN_H + 6), (-18, PAN_H + 1)])
        .close()
        .extrude(PAN_W + 4)
    )
    pan = pan.cut(wedge)
    # Ergonomic rounded handle extending to +y with hanging hole
    handle = (
        cq.Workplane("XY", origin=(0, 56, 0))
        .box(22.0, 66.0, 15.0, centered=(True, True, False))
        .edges("|Z").fillet(9.0)
        .edges(">Z").fillet(3.0)
    )
    neck = cq.Workplane("XY", origin=(0, 26, 0)).box(24.0, 14.0, 16.0, centered=(True, True, False)).edges("|Z").fillet(4.0)
    hang_hole = cq.Workplane("XY", origin=(0, 77, 0)).circle(4.5).extrude(25.0)
    return pan.union(neck).union(handle).cut(hang_hole)


def make_brush_back():
    # Matching mini hand-brush body seated cleanly in the pan
    grip = (
        cq.Workplane("XY", origin=(0, -12, 22.4))
        .box(76.0, 22.0, 14.0, centered=(True, True, False))
        .edges("|Z").fillet(8.0)
        .edges(">Z").chamfer(1.5)
    )
    stem = (
        cq.Workplane("XY", origin=(0, 30, 22.4))
        .box(16.0, 66.0, 14.0, centered=(True, True, False))
        .edges("|Z").fillet(7.0)
        .edges(">Z").chamfer(1.5)
    )
    hole = cq.Workplane("XY", origin=(0, 54, 20.4)).circle(3.5).extrude(20.0)
    # Open socket faces up on the plate. Both grip and stem share the same flat top.
    socket = cq.Workplane("XY", origin=(0, -12, 24.4)).box(64.4, 10.4, 6)
    return grip.union(stem).cut(hole).cut(socket)


def make_bristles():
    # A 4 mm spine carries 35 flexible, 1 mm thick sweeping fins.
    head = cq.Workplane("XY", origin=(0, -12, 12.3)).box(69, 10, 19.8)
    slots = (cq.Workplane("XY", origin=(0, -12, 1.4))
             .rarray(2, 1, 34, 1).rect(1, 12).extrude(16.8))
    tongue = cq.Workplane("XY", origin=(0, -12, 24.7)).box(64, 10, 5)
    return head.cut(slots).union(tongue)


def build(d):
    d.title = "Desk Mini Dustpan & Brush"
    d.part("dustpan", make_dustpan(), label="Mini Dustpan", color="#5b9a8b", roughness=0.78,
           note="Matte sage PLA, prints flat with zero support.")
    d.part("brush_handle", make_brush_back(), label="Brush Handle", color="#ece9e0", explode=(0, 0, 34),
           print_rot=(180, 0, 0), roughness=0.80, note="Warm matte cream PLA.")
    d.part("brush_bristles", make_bristles(), label="Soft Bristles", color="#d97757", explode=(0, 0, 18),
           material="TPU", print_rot=(90, 0, 0), roughness=0.92, note="TPU flexible bristle insert.")

    d.clearance("brush_handle", "brush_bristles", 0.19, maximum=0.21, label="Brush socket clearance")
    d.drive("Lift brush from pan", 36, unit="mm", seconds=3.0, samples=21)
    d.move("brush_handle", slide=(0, 0, 36))
    d.move("brush_bristles", slide=(0, 0, 36))

    d.step("Print the PLA pan flat and the handle socket up.", "dustpan", "brush_handle")
    d.step("Print the TPU comb on its side. Dry-fit the tongue in the 5 mm socket, then secure it with flexible adhesive compatible with PLA and TPU.", "brush_handle", "brush_bristles")
    d.step("Nest the brush cleanly on top of the mini dustpan.", "dustpan", "brush_handle", "brush_bristles")
    d.view = [0.62, -0.92, 1.30]
