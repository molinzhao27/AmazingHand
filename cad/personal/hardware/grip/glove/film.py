"""Hand calculations for a thin rubber film. Pure functions, no geometry files, so they are easy to test.

Rubber: incompressible neo-Hookean, one shear modulus. Published 300 % stresses bracket it:
latex about 2.5 MPa and nitrile about 5 MPa (US8117672B2), other nitrile above 7 MPa (US7176260B2).
Real films are stiffer at small stretch than this fit, so HIGH doubles the 7 MPa case.
"""
import numpy as np

E_MPA = {"low": 1.9, "nominal": 3.8, "high": 10.6}  # small-strain E = 3 mu


def mu_from_300(stress_mpa):
    lam = 4.0
    return stress_mpa / (lam - lam ** -2)


def tension(strain, thickness, e_mpa, wide=True):
    """N per mm of film width, per original width. Zero when slack: film buckles, it does not push."""
    lam = 1 + np.maximum(np.asarray(strain, float), 0)
    # wide: the neighbouring film stops it narrowing (pure shear); otherwise a free strip
    s = lam - lam ** -3 if wide else lam - lam ** -2
    return e_mpa / 3 * s * thickness


def hoop(core_girth, glove_girth):
    """Stretch if the core is bigger, spare film if it is smaller. A single flat pinch is half the spare."""
    strain = core_girth / glove_girth - 1
    spare = max(0.0, glove_girth - core_girth)
    return {"strain": max(strain, 0.0), "spare_mm": spare, "fold_mm": spare / 2}


def squeeze(core_girth, glove_girth, thickness, e_mpa):
    """Contact pressure in kPa on an average round section."""
    t = tension(core_girth / glove_girth - 1, thickness, e_mpa)
    return float(t / (core_girth / 2 / np.pi) * 1000)


def finger_paths(lengths, bends_deg, r_back, r_palm):
    """Film length from web to tip along the back and along the palm side of a bent finger.

    Back: wraps each knuckle. Palm: follows the outline into each crease. Film longer than the palm value
    has to buckle into a crease. Film shorter than it can bridge the crease and stay out.
    """
    q = np.radians(np.asarray(bends_deg, float))
    return float(sum(lengths) + np.sum(r_back * q)), float(sum(lengths) - 2 * np.sum(r_palm * np.tan(q / 2)))


def closing_moment(lengths, bends_deg, r_back, r_palm, free_length, half_girth, thickness, e_mpa):
    """N mm by which the glove opens each joint. Assumes film slides freely, so stretch is even along each side."""
    back, palm = finger_paths(lengths, bends_deg, r_back, r_palm)
    tb = tension(back / free_length - 1, thickness, e_mpa, wide=False) * half_girth
    tp = tension(palm / free_length - 1, thickness, e_mpa, wide=False) * half_girth
    return float(tb * r_back - tp * r_palm), float(tb), float(tp)
