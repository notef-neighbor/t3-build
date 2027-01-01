"""What a material is: mass, strength, optical finish, and DFM traits. One table, and one way to read a name."""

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
    # Optical properties (single source of truth for `t3build render` and future optical simulation)
    ior: float | None = None
    roughness: float = 0.45
    metallic: float = 0.0
    transmission: float = 0.0
    clearcoat: float = 0.0
    absorption: tuple[float, float, float, float] | None = None  # (r, g, b, density_per_m) linear tint & 1/m
    finish: str = "satin"  # glossy|satin|matte|matte_grain|sintered|frosted|anodized|brushed|raw
    # Physical / DFM / elastomer FEA properties (None = unknown -> notEvaluated)
    elongation_pct: float | None = None
    brittle: bool | None = None
    linear_strain_limit_pct: float | None = None
    elastomer: bool = False
    shrinkage_pct: float | None = None
    max_service_temp_c: float | None = None
    # Thermal properties (None = unknown/anisotropic/grade-dependent -> notEvaluated)
    thermal_conductivity_w_mk: float | None = None  # W/(m·K)
    thermal_expansion_1e6_k: float | None = None  # 10^-6 / K (µm/(m·K))
    specific_heat_j_kgk: float | None = None  # J/(kg·K)


_PRINTED = "typical filament data sheet, loaded along the layers. Prints scatter widely"
_WROUGHT = "handbook value of the common wrought grade"
_DENSITY = "handbook density. Its stiffness depends on the direction or the grade"

TABLE = {m.name: m for m in (
    Material("PLA", 1.24, 2400, .35, 45, _PRINTED,
             ior=1.46, roughness=0.42, metallic=0.0, clearcoat=0.08, finish="satin",
             elongation_pct=4.0, brittle=True, linear_strain_limit_pct=2.0, shrinkage_pct=0.3, max_service_temp_c=55.0,
             thermal_conductivity_w_mk=0.13, thermal_expansion_1e6_k=68.0, specific_heat_j_kgk=1800.0),
    Material("PETG", 1.27, 2000, .38, 42, _PRINTED,
             ior=1.54, roughness=0.26, metallic=0.0, clearcoat=0.30, finish="glossy",
             elongation_pct=15.0, brittle=False, linear_strain_limit_pct=3.0, shrinkage_pct=0.4, max_service_temp_c=70.0,
             thermal_conductivity_w_mk=0.19, thermal_expansion_1e6_k=60.0, specific_heat_j_kgk=1200.0),
    Material("ABS", 1.04, 2000, .37, 38, _PRINTED,
             ior=1.54, roughness=0.38, metallic=0.0, clearcoat=0.12, finish="satin",
             elongation_pct=12.0, brittle=False, linear_strain_limit_pct=3.0, shrinkage_pct=0.7, max_service_temp_c=95.0,
             thermal_conductivity_w_mk=0.17, thermal_expansion_1e6_k=90.0, specific_heat_j_kgk=1400.0),
    Material("ASA", 1.07, 2000, .37, 40, _PRINTED,
             ior=1.54, roughness=0.40, metallic=0.0, clearcoat=0.10, finish="satin",
             elongation_pct=12.0, brittle=False, linear_strain_limit_pct=3.0, shrinkage_pct=0.6, max_service_temp_c=95.0,
             thermal_conductivity_w_mk=0.17, thermal_expansion_1e6_k=95.0, specific_heat_j_kgk=1400.0),
    Material("NYLON", 1.14, 1500, .39, 55, _PRINTED + ". Moisture softens it",
             ior=1.53, roughness=0.48, metallic=0.0, clearcoat=0.05, finish="matte",
             elongation_pct=30.0, brittle=False, linear_strain_limit_pct=4.0, shrinkage_pct=1.5, max_service_temp_c=110.0,
             thermal_conductivity_w_mk=0.25, thermal_expansion_1e6_k=85.0, specific_heat_j_kgk=1700.0),
    Material("PA12", 1.01, 1650, .39, 48, "typical data sheet of sintered PA 12",
             ior=1.53, roughness=0.72, metallic=0.0, clearcoat=0.0, finish="sintered",
             elongation_pct=18.0, brittle=False, linear_strain_limit_pct=3.5, shrinkage_pct=2.5, max_service_temp_c=120.0,
             thermal_conductivity_w_mk=0.24, thermal_expansion_1e6_k=100.0, specific_heat_j_kgk=1650.0),
    Material("TPU", 1.21, 26, .48, 20, _PRINTED + ". Shore 95A, small strain only",
             ior=1.48, roughness=0.64, metallic=0.0, clearcoat=0.05, finish="matte_grain",
             elongation_pct=450.0, brittle=False, linear_strain_limit_pct=5.0, elastomer=True, shrinkage_pct=0.8, max_service_temp_c=80.0,
             thermal_conductivity_w_mk=0.19, thermal_expansion_1e6_k=150.0, specific_heat_j_kgk=1700.0),
    Material("TPU TRANSLUCENT", 1.21, 26, .48, 20, _PRINTED + ". Translucent Shore 95A, small strain only",
             ior=1.48, roughness=0.34, metallic=0.0, transmission=0.74, clearcoat=0.08,
             absorption=(0.94, 0.96, 0.98, 32.0), finish="frosted",
             elongation_pct=450.0, brittle=False, linear_strain_limit_pct=5.0, elastomer=True, shrinkage_pct=0.8, max_service_temp_c=80.0,
             thermal_conductivity_w_mk=0.19, thermal_expansion_1e6_k=150.0, specific_heat_j_kgk=1700.0),
    Material("RESIN", 1.15, None, None, None, "unspecified photopolymer resin. Grades range from rubbery to brittle glass",
             ior=1.50, roughness=0.22, metallic=0.0, clearcoat=0.35, finish="satin",
             elongation_pct=None, brittle=True, linear_strain_limit_pct=2.0, shrinkage_pct=1.0),
    Material("RESIN 8001", 1.13, 2200, .38, 42, "rigid clear SLA photopolymer (8001 / WaterShed class). Brittle fracture around 4% elongation",
             ior=1.50, roughness=0.04, metallic=0.0, transmission=0.96, clearcoat=0.90,
             absorption=(0.86, 0.94, 1.00, 32.0), finish="glossy",
             elongation_pct=4.0, brittle=True, linear_strain_limit_pct=2.0, shrinkage_pct=0.8, max_service_temp_c=50.0,
             thermal_conductivity_w_mk=0.20, thermal_expansion_1e6_k=85.0, specific_heat_j_kgk=1500.0),
    Material("SILICONE", 1.12, 2.0, .49, None, "typical Shore 50A silicone elastomer; hyperelastic, small strain only",
             ior=1.43, roughness=0.52, metallic=0.0, transmission=0.15, clearcoat=0.02, finish="matte",
             elongation_pct=300.0, brittle=False, linear_strain_limit_pct=5.0, elastomer=True, shrinkage_pct=0.5, max_service_temp_c=200.0,
             thermal_conductivity_w_mk=0.20, thermal_expansion_1e6_k=250.0, specific_heat_j_kgk=1250.0),
    Material("PC", 1.20, 2300, .37, None, _PRINTED,
             ior=1.58, roughness=0.28, metallic=0.0, clearcoat=0.25, finish="glossy",
             elongation_pct=10.0, brittle=False, linear_strain_limit_pct=3.0, shrinkage_pct=0.6, max_service_temp_c=115.0,
             thermal_conductivity_w_mk=0.20, thermal_expansion_1e6_k=65.0, specific_heat_j_kgk=1200.0),
    Material("POM", 1.41, 2800, .35, None, "typical data sheet of the copolymer",
             ior=1.48, roughness=0.30, metallic=0.0, clearcoat=0.18, finish="satin",
             elongation_pct=25.0, brittle=False, linear_strain_limit_pct=3.0, shrinkage_pct=2.0, max_service_temp_c=100.0,
             thermal_conductivity_w_mk=0.23, thermal_expansion_1e6_k=110.0, specific_heat_j_kgk=1460.0),
    Material("ALUMINUM", 2.70, 69000, .33, 240, "6061-T6. Other grades yield between 30 and 500 MPa",
             roughness=0.28, metallic=0.92, clearcoat=0.15, finish="anodized",
             elongation_pct=12.0, brittle=False, linear_strain_limit_pct=0.5, shrinkage_pct=0.0, max_service_temp_c=200.0,
             thermal_conductivity_w_mk=167.0, thermal_expansion_1e6_k=23.6, specific_heat_j_kgk=896.0),
    Material("STEEL", 7.85, 200000, .30, 250, "structural steel, ASTM A36",
             roughness=0.30, metallic=0.95, finish="brushed",
             elongation_pct=20.0, brittle=False, linear_strain_limit_pct=0.5, shrinkage_pct=0.0, max_service_temp_c=400.0,
             thermal_conductivity_w_mk=51.0, thermal_expansion_1e6_k=12.0, specific_heat_j_kgk=486.0),
    Material("STAINLESS", 7.9, 193000, .29, None, _WROUGHT + ", 304",
             roughness=0.24, metallic=0.96, finish="brushed",
             elongation_pct=40.0, brittle=False, linear_strain_limit_pct=0.5, shrinkage_pct=0.0, max_service_temp_c=500.0,
             thermal_conductivity_w_mk=16.2, thermal_expansion_1e6_k=17.2, specific_heat_j_kgk=500.0),
    Material("IRON", 7.87, 211000, .29, None, "handbook value of pure iron. Cast iron is softer",
             roughness=0.40, metallic=0.92, finish="raw",
             brittle=False, linear_strain_limit_pct=0.5, shrinkage_pct=0.0,
             thermal_conductivity_w_mk=80.0, thermal_expansion_1e6_k=11.8, specific_heat_j_kgk=449.0),
    Material("BRASS", 8.5, 100000, .34, None, _WROUGHT,
             roughness=0.24, metallic=0.96, finish="brushed",
             brittle=False, linear_strain_limit_pct=0.5, shrinkage_pct=0.0,
             thermal_conductivity_w_mk=115.0, thermal_expansion_1e6_k=20.0, specific_heat_j_kgk=380.0),
    Material("BRONZE", 8.8, 110000, .34, None, _WROUGHT,
             roughness=0.28, metallic=0.94, finish="brushed",
             brittle=False, linear_strain_limit_pct=0.5, shrinkage_pct=0.0,
             thermal_conductivity_w_mk=60.0, thermal_expansion_1e6_k=18.0, specific_heat_j_kgk=380.0),
    Material("COPPER", 8.96, 117000, .34, None, _WROUGHT,
             roughness=0.22, metallic=0.97, finish="brushed",
             brittle=False, linear_strain_limit_pct=0.5, shrinkage_pct=0.0,
             thermal_conductivity_w_mk=398.0, thermal_expansion_1e6_k=16.5, specific_heat_j_kgk=385.0),
    Material("TITANIUM", 4.5, 105000, .34, None, _WROUGHT,
             roughness=0.32, metallic=0.93, finish="anodized",
             brittle=False, linear_strain_limit_pct=0.5, shrinkage_pct=0.0,
             thermal_conductivity_w_mk=None, thermal_expansion_1e6_k=8.6, specific_heat_j_kgk=523.0),
    Material("MAGNESIUM", 1.74, 45000, .35, None, _WROUGHT,
             roughness=0.34, metallic=0.92, finish="brushed",
             brittle=False, linear_strain_limit_pct=0.5, shrinkage_pct=0.0,
             thermal_conductivity_w_mk=96.0, thermal_expansion_1e6_k=26.0, specific_heat_j_kgk=1020.0),
    Material("GLASS", 2.5, 70000, .22, None, "soda-lime glass. It breaks and never yields",
             ior=1.52, roughness=0.02, metallic=0.0, transmission=0.95, clearcoat=0.95,
             absorption=(0.94, 0.99, 0.96, 14.0), finish="glossy",
             elongation_pct=0.1, brittle=True, linear_strain_limit_pct=0.1, shrinkage_pct=0.0, max_service_temp_c=300.0,
             thermal_conductivity_w_mk=1.05, thermal_expansion_1e6_k=8.6, specific_heat_j_kgk=840.0),
    Material("CONCRETE", 2.4, None, None, None, _DENSITY,
             roughness=0.88, metallic=0.0, finish="raw", brittle=True),
    Material("FR4", 1.85, None, None, None, _DENSITY,
             ior=1.55, roughness=0.42, metallic=0.0, clearcoat=0.15, finish="satin", brittle=True, max_service_temp_c=130.0),
    Material("BIRCH PLYWOOD", .65, None, None, 40, "typical bending strength along the grain of the faces",
             roughness=0.72, metallic=0.0, finish="raw"),
    Material("PLYWOOD", .65, None, None, 35, "typical bending strength along the grain of the faces",
             roughness=0.74, metallic=0.0, finish="raw"),
    Material("WOOD", .6, None, None, None, _DENSITY,
             roughness=0.75, metallic=0.0, finish="raw"),
)}  # fmt: skip

_SAME = {
    "ALUMINIUM": "ALUMINUM", "ALUMINUM 6061": "ALUMINUM", "ALUMINIUM 6061": "ALUMINUM",
    "ALUMINUM 6061 T6": "ALUMINUM", "ALUMINIUM 6061 T6": "ALUMINUM", "A6061": "ALUMINUM",
    "AL 6061": "ALUMINUM", "AL6061": "ALUMINUM", "CNC AL6061": "ALUMINUM", "ANODIZED ALUMINUM": "ALUMINUM",
    "STAINLESS STEEL": "STAINLESS",
    "NYLON PA12": "PA12", "PA 12": "PA12", "PA12 SLS": "PA12", "SLS PA12": "PA12",
    "JLC PA12 SLS": "PA12", "JLC3DP PA12 SLS": "PA12",
    "TPU 95A": "TPU", "TPU95A": "TPU", "MATTE TPU": "TPU",
    "JLC TPU95A": "TPU", "JLC TPU95A MATTE": "TPU", "JLC TPU 95A": "TPU", "JLC3DP TPU95A": "TPU",
    "FROSTED TPU": "TPU TRANSLUCENT", "TRANSLUCENT TPU": "TPU TRANSLUCENT",
    "JLC TPU TRANSLUCENT": "TPU TRANSLUCENT", "TPU 95A TRANSLUCENT": "TPU TRANSLUCENT",
    "8001": "RESIN 8001", "8001 CLEAR": "RESIN 8001", "8001 CLEAR RESIN": "RESIN 8001",
    "CLEAR RESIN 8001": "RESIN 8001", "SLA 8001": "RESIN 8001", "SLA 8001 CLEAR": "RESIN 8001",
    "JLC 8001 CLEAR": "RESIN 8001", "JLC3DP 8001": "RESIN 8001", "JLC3DP 8001 CLEAR": "RESIN 8001",
    "WATERSHED": "RESIN 8001",
    "FR 4": "FR4",
}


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
    return (
        material
        if words == named[0]
        else replace(
            material,
            young=None,
            poisson=None,
            yield_mpa=None,
            thermal_conductivity_w_mk=None,
            thermal_expansion_1e6_k=None,
            specific_heat_j_kgk=None,
        )
    )


def density(name="") -> float:
    """In g/cm³. What nobody knows here counts as PLA, the material that a printer most likely holds."""
    return (find(name) or TABLE["PLA"]).density


def knowing(what) -> str:
    """The names whose property `what` is in the table, for a message."""
    return ", ".join(m.name for m in TABLE.values() if getattr(m, what) is not None)
