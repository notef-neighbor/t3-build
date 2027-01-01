"""What a material is, for the weight of a part and for its strength. One table, and one way to read a name."""

from __future__ import annotations

import re
from dataclasses import dataclass, replace


@dataclass(frozen=True)
class Material:
    """A property that is None is not known, and whatever needs it is reported as not evaluated."""

    name: str
    density: float  # g/cm³
    young: float | None  # MPa
    poisson: float | None
    yield_mpa: float | None
    source: str


_PRINTED = "typical filament data sheet, loaded along the layers. Prints scatter widely"
_WROUGHT = "handbook value of the common wrought grade"
_DENSITY = "handbook density. Its stiffness depends on the direction or the grade"

TABLE = {m.name: m for m in (
    Material("PLA", 1.24, 2400, .35, 45, _PRINTED),
    Material("PETG", 1.27, 2000, .38, 42, _PRINTED),
    Material("ABS", 1.04, 2000, .37, 38, _PRINTED),
    Material("ASA", 1.07, 2000, .37, 40, _PRINTED),
    Material("NYLON", 1.14, 1500, .39, 55, _PRINTED + ". Moisture softens it"),
    Material("PA12", 1.01, 1650, .39, 48, "typical data sheet of sintered PA 12"),
    Material("TPU", 1.21, 26, .48, 20, _PRINTED + ". Shore 95A, small strain only"),
    Material("PC", 1.20, 2300, .37, None, _PRINTED),
    Material("POM", 1.41, 2800, .35, None, "typical data sheet of the copolymer"),
    Material("ALUMINUM", 2.70, 69000, .33, 240, "6061-T6. Other grades yield between 30 and 500 MPa"),
    Material("STEEL", 7.85, 200000, .30, 250, "structural steel, ASTM A36"),
    Material("STAINLESS", 7.9, 193000, .29, None, _WROUGHT + ", 304"),
    Material("IRON", 7.87, 211000, .29, None, "handbook value of pure iron. Cast iron is softer"),
    Material("BRASS", 8.5, 100000, .34, None, _WROUGHT),
    Material("BRONZE", 8.8, 110000, .34, None, _WROUGHT),
    Material("COPPER", 8.96, 117000, .34, None, _WROUGHT),
    Material("TITANIUM", 4.5, 105000, .34, None, _WROUGHT),
    Material("MAGNESIUM", 1.74, 45000, .35, None, _WROUGHT),
    Material("GLASS", 2.5, 70000, .22, None, "soda-lime glass. It breaks and never yields"),
    Material("CONCRETE", 2.4, None, None, None, _DENSITY),
    Material("FR4", 1.85, None, None, None, _DENSITY),
    Material("BIRCH PLYWOOD", .65, None, None, 40, "typical bending strength along the grain of the faces"),
    Material("PLYWOOD", .65, None, None, 35, "typical bending strength along the grain of the faces"),
    Material("WOOD", .6, None, None, None, _DENSITY),
)}  # fmt: skip

_SAME = {"ALUMINIUM": "ALUMINUM", "ALUMINUM 6061": "ALUMINUM", "ALUMINIUM 6061": "ALUMINUM", "ALUMINUM 6061 T6": "ALUMINUM",
         "ALUMINIUM 6061 T6": "ALUMINUM", "A6061": "ALUMINUM", "STAINLESS STEEL": "STAINLESS", "NYLON PA12": "PA12", "PA 12": "PA12",
         "FR 4": "FR4"}


def _words(name):
    # A mark such as "?" or "+" is a word of its own, so that it counts as something that the table does not know.
    return frozenset(re.findall(r"[^\W_]+|[^\w\s,;:/().-]", (name or "").upper()))


_KNOWN = {_words(name): TABLE[key] for name, key in [*zip(TABLE, TABLE), *_SAME.items()]}


def find(name) -> Material | None:
    """The one material that a name speaks of, in any case, order and punctuation. None if it names none or several.

    Further words, such as a grade or a filler ("PETG-CF", "Aluminum 7075"), hardly change the density, but may change
    stiffness and strength by a factor, so those are then unknown.
    """
    words = _words(name)
    named = [known for known in _KNOWN if known <= words]
    named = [known for known in named if not any(known < other for other in named)]  # "stainless steel" is not "steel"
    if len({_KNOWN[known].name for known in named}) != 1:
        return None
    material = _KNOWN[named[0]]
    return material if words == named[0] else replace(material, young=None, poisson=None, yield_mpa=None)


def density(name="") -> float:
    """In g/cm³. What nobody knows here counts as PLA, the material that a printer most likely holds."""
    return (find(name) or TABLE["PLA"]).density


def knowing(what) -> str:
    """The names whose property `what` is in the table, for a message."""
    return ", ".join(m.name for m in TABLE.values() if getattr(m, what) is not None)
