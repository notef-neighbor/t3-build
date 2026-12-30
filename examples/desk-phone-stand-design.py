"""Warm Matte Desk Phone & Pen Stand — everyday 3D-printable object for T3 Build.

Base tray with pen cup and hinged phone backrest that tilts smoothly.
x: width, y: depth, z: up.
"""
from __future__ import annotations

import math

import cadquery as cq

D, H_BASE = 78.0, 8.0
CUP_R = 19.0
CUP_X, CUP_Y = 31.0, 19.0
HINGE_X, HINGE_Y, HINGE_Z = -18.0, -4.0, 15.0


def make_base(width, cup_height, angle):
    base = cq.Workplane("XY").box(width, D, H_BASE, centered=(True, True, False)).edges("|Z").fillet(10.0)
    base = base.faces(">Z").edges().chamfer(1.0)
    # Catchall tray pocket on front-left
    tray = cq.Workplane("XY", origin=(-18.0, -24.0, 3.2)).box(54.0, 20.0, 8.0, centered=(True, True, False)).edges("|Z").fillet(5.0)
    base = base.cut(tray)
    # Integrated pen cup on back-right
    cup_out = cq.Workplane("XY", origin=(CUP_X, CUP_Y, 0.0)).circle(CUP_R).extrude(cup_height)
    cup_in = cq.Workplane("XY", origin=(CUP_X, CUP_Y, 3.5)).circle(CUP_R - 2.6).extrude(cup_height)
    base = base.union(cup_out).cut(cup_in)
    # Two hinge ears bracketing the backrest knuckle with 1 mm clearance per side
    for sx in (-36.0, 0.0):
        ear = cq.Workplane("XY", origin=(sx, HINGE_Y, H_BASE - 1.0)).box(5.0, 12.0, 12.5, centered=(True, True, False)).edges("|X").fillet(2.0)
        pin_hole = cq.Workplane("YZ", origin=(sx - 4.0, HINGE_Y, HINGE_Z)).circle(2.5).extrude(8.0)
        base = base.union(ear).cut(pin_hole)
    # Rotating the flat back about X gives y*cos(a) - z*sin(a) = 4
    # relative to the pivot. Recess the foot to clear the rotating knuckle.
    a = math.radians(angle)
    low = 4 / math.cos(a) + 6 * math.tan(a)
    high = 4 / math.cos(a) + 22 * math.tan(a)
    foot = H_BASE - 1 - HINGE_Z
    stop = (cq.Workplane("YZ", origin=(HINGE_X - 12, HINGE_Y, HINGE_Z))
            .polyline([(low, foot), (high + 5, foot), (high + 5, 22), (high, 22), (low, 6)])
            .close().extrude(24))
    return base.union(stop)


def make_backrest(angle):
    # Center hinge knuckle between x = -32.5 and x = -3.5 (width 29 mm)
    knuckle = cq.Workplane("YZ", origin=(-32.5, HINGE_Y, HINGE_Z)).circle(4.5).extrude(29.0)
    # The knuckle, stem and plate share a flat back 4 mm behind the pivot.
    flat = cq.Workplane("XY", origin=(HINGE_X, HINGE_Y + 9, HINGE_Z)).box(32, 10, 12)
    knuckle = knuckle.cut(flat)
    stem = cq.Workplane("XY", origin=(HINGE_X, HINGE_Y + 0.5, HINGE_Z)).box(29.0, 7.0, 9.0, centered=(True, True, False))
    plate = cq.Workplane("XY", origin=(HINGE_X, HINGE_Y + 0.5, HINGE_Z + 8.0)).box(54.0, 7.0, 68.0, centered=(True, True, False)).edges("|Y and >Z").fillet(6.0)
    # The front stop rises on a 45° slope when printed on the back.
    lip = (
        cq.Workplane("YZ", origin=(HINGE_X - 27, HINGE_Y, HINGE_Z))
        .polyline([(-2, 8), (-17, 8), (-23, 14), (-23, 18.5), (-20, 18.5),
                   (-14, 12.5), (-2, 12.5)])
        .close().extrude(54)
        .edges("|Z and <Y").fillet(2)
    )
    # Charging cable pass-through slot
    slot = cq.Workplane("XY", origin=(HINGE_X, HINGE_Y - 12.0, HINGE_Z + 7.5)).box(14.0, 28.0, 14.0, centered=(True, True, False))
    bore = cq.Workplane("YZ", origin=(-33.5, HINGE_Y, HINGE_Z)).circle(2.5).extrude(31.0)
    body = knuckle.union(stem).union(plate).union(lip).cut(slot).cut(bore)
    return body.rotate((HINGE_X - 10.0, HINGE_Y, HINGE_Z), (HINGE_X + 10.0, HINGE_Y, HINGE_Z), -angle)


def make_pin():
    pin = cq.Workplane("YZ", origin=(-39.0, HINGE_Y, HINGE_Z)).circle(2.15).extrude(45.0)
    cap = cq.Workplane("YZ", origin=(-41.0, HINGE_Y, HINGE_Z)).circle(4.4).extrude(2.4)
    return pin.union(cap)


def make_coaster():
    return cq.Workplane("XY", origin=(CUP_X, CUP_Y, 4.0)).circle(CUP_R - 3.2).extrude(2.4)


def build(d):
    d.title = "Desk Phone & Pen Stand"
    d.summary = ("For portrait use. A 77.8 mm wide phone clears the 48 mm cup at 10° and 14°. "
                 "Check the fit with a taller cup, steeper tilt or a case.")
    d.settings.setdefault("colorLimit", 1)  # One filament per plate unless overridden.
    angle = d.param("angle", 14, 10, 20, label="Backrest tilt", unit="°", step=1)
    width = d.param("width", 110, 108, 140, label="Stand width", step=2)
    cup_height = d.param("cup_height", 48, 36, 76, label="Pen cup height", step=2)
    d.part("base_tray", make_base(width, cup_height, angle), label="Base & Pen Cup", color="#ece9e0", roughness=0.82,
           note="Matte cream PLA, prints flat with zero support.")
    d.part("phone_backrest", make_backrest(angle), label="Tilt Backrest", color="#d97757", explode=(0, 0, 44),
           print_rot=(angle - 90, 0, 0), roughness=0.65, note="Terracotta matte PLA.")
    d.part("hinge_pin", make_pin(), label="Hinge Pin", color="#3d434a", explode=(-48, 0, 0),
           print_rot=(0, -90, 0), roughness=0.5, note="Slide through ears and backrest.")
    collar = cq.Workplane("YZ", origin=(2.9, HINGE_Y, HINGE_Z)).circle(4.4).circle(2.3).extrude(3)
    d.part("pin_collar", collar, label="Pin Retainer", color="#3d434a", explode=(32, 0, 0),
           print_rot=(0, -90, 0), note="Bond to the pin only, leaving the hinge free.")
    d.clearance("pin_collar", "hinge_pin", 0.14, maximum=0.16, label="Collar glue gap")
    d.clearance("base_tray", "phone_backrest", 0, maximum=0.001, label="Backrest seated on stop")
    d.part("cup_pad", make_coaster(), label="Pen Cup Pad", color="#4e9f8e", explode=(0, 0, 58),
           roughness=0.75, note="Soft accent base pad.")

    d.drive("Tilt phone angle", 20, seconds=3.2, samples=21)
    d.move("phone_backrest", axis=(1, 0, 0), pivot=(HINGE_X, HINGE_Y, HINGE_Z), degrees=20)

    d.step("Print the five parts as oriented without supports.", "base_tray", "phone_backrest", "hinge_pin", "pin_collar", "cup_pad")
    d.step("Drop the teal accent pad into the bottom of the pen cup.", "base_tray", "cup_pad")
    d.step("Align the terracotta backrest between the hinge ears and push the pin home.", "base_tray", "phone_backrest", "hinge_pin")
    d.step("Bond the collar flush with the pin tip, leaving a gap at the ear. Let it cure, then tilt the backrest against the stop before loading.", "pin_collar", "hinge_pin", "phone_backrest")
    d.view = [0.55, -0.95, 1.35]
