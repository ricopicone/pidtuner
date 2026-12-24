"""The placement rule and its two dials, against values computed with the
code of the study that fitted and tested them (``tests/data/placement_reference.json``
says which code and which frozen rule files)."""
import json
from math import atan, degrees
from pathlib import Path

import control as ct
import numpy as np
import pytest

from pidtuner import placement
from pidtuner.designs import equal_zeros, phase_needed
from pidtuner.margins import check_loop

REFERENCE = json.loads((Path(__file__).parent / "data" / "placement_reference.json").read_text())
CASES = REFERENCE["cases"]
IDS = [f"{c['plant']}-{c['wc']:.3g}-N{c['N']:g}" for c in CASES]
each_case = pytest.mark.parametrize("case", CASES, ids=IDS)


def _plant(case):
    return ct.tf(case["num"], case["den"])


def _at(case):
    """The plant's value at the crossover, the phase needed and the lead of the zeros."""
    P = complex(_plant(case)(1j * case["wc"]))
    theta = phase_needed(P, 60.0)
    return P, theta, theta + degrees(atan(1 / case["N"]))


def test_the_reference_has_cases_with_and_without_the_cap_for_both_filters():
    assert len(CASES) >= 20
    assert {(c["capped"], c["N"]) for c in CASES} == {(False, 3.0), (False, 10.0), (True, 3.0), (True, 10.0)}


@each_case
def test_the_slopes_at_the_crossover_are_the_studys(case):
    gain_slope, phase_slope = placement.slopes(_plant(case), case["wc"])
    assert gain_slope == pytest.approx(case["sa"], rel=1e-9, abs=1e-9) and phase_slope == pytest.approx(case["sp"], rel=1e-9, abs=1e-9)
    _, theta, psi = _at(case)
    assert theta == pytest.approx(case["theta"], abs=1e-9) and psi == pytest.approx(case["psi"], abs=1e-9)


def test_the_slopes_of_an_integrator_with_a_lag_are_known_in_closed_form():
    # 1/(s (s + 1)) at w = 1: the gain falls by 1 for the integrator and by w^2/(1 + w^2) = 1/2 for the lag;
    # the phase is -90° - atan(w), whose slope against log w is -w/(1 + w^2) = -1/2
    gain_slope, phase_slope = placement.slopes(ct.tf([1], [1, 1, 0]), 1.0)
    assert gain_slope == pytest.approx(-1.5) and phase_slope == pytest.approx(-0.5)


@each_case
def test_the_corner_of_equal_zeros_is_the_studys_and_that_of_the_equal_zeros_design(case):
    P, theta, psi = _at(case)
    kappa = placement.equal_zeros_corner(psi)
    assert kappa == pytest.approx(case["equal"], rel=1e-9)
    C = equal_zeros(P, case["wc"], theta, case["N"])
    Ti = (C.Kp + C.Ki * C.Tf) / C.Ki  # K/Ki, with K = Kp + Ki Tf
    assert kappa == pytest.approx(1 / (case["wc"] * Ti), rel=1e-9)


@each_case
def test_the_rules_corner_is_the_studys(case):
    _, _, psi = _at(case)
    assert placement.rule_corner(psi, case["sp"], case["N"]) == pytest.approx(case["rule"], rel=1e-9)


def test_the_cap_acts_only_where_the_phase_is_steep():
    # the first part alone is 0.183 exp(-0.196 psi/90 - 0.691 sp), with sp held within -1.671 and -0.104
    assert placement.rule_corner(60.0, -1.0, 3.0) == pytest.approx(0.65 * np.exp(-1.26745984553757 - 0.1960544094481939 * 60 / 90
                                                                               + 0.6908548752705795 * 1.0))
    first = lambda psi, sp: 0.65 * np.exp(-1.26745984553757 - 0.1960544094481939 * psi / 90 - 0.6908548752705795 * sp)  # noqa: E731
    cap = lambda psi, sp: 0.575 * np.exp(0.8044233512444141) * (np.hypot(1, 1 / 3) * np.cos(np.radians(psi))) ** 0.5438769808359536 \
        * (-sp) ** -1.3298035858985668  # noqa: E731
    # at a lead of 85° the cap is far below the first part, and it sets in below a slope of -1.5
    assert cap(85.0, -1.49) < 0.5 * first(85.0, -1.49)
    assert placement.rule_corner(85.0, -1.49, 3.0) == pytest.approx(first(85.0, -1.49))
    assert placement.rule_corner(85.0, -1.51, 3.0) == pytest.approx(cap(85.0, -1.51))
    # at a lead of 60° the cap is above the first part there, so it changes nothing
    assert first(60.0, -1.51) < cap(60.0, -1.51)
    assert placement.rule_corner(60.0, -1.51, 3.0) == pytest.approx(first(60.0, -1.51))
    # the slope is held in the range of the fit, whose upper end is -0.1035
    assert placement.rule_corner(60.0, -0.05, 3.0) == placement.rule_corner(60.0, 0.3, 3.0) == pytest.approx(first(60.0, -0.10354919373685371))


@each_case
def test_the_position_dial_is_the_studys_and_ends_at_equal_zeros_and_at_the_rule(case):
    _, _, psi = _at(case)
    for position, expected in case["position"].items():
        assert placement.position_corner(psi, case["sp"], case["N"], float(position)) == pytest.approx(expected, rel=1e-9)
    assert placement.position_corner(psi, case["sp"], case["N"], 0.0) == pytest.approx(case["equal"], rel=1e-9)
    assert placement.position_corner(psi, case["sp"], case["N"], 1.0) == pytest.approx(case["rule"], rel=1e-9)


@pytest.mark.parametrize("position", [-0.01, 1.01, float("nan")])
def test_the_position_dial_goes_from_0_to_1_only(position):
    with pytest.raises(ValueError, match="from 0"):
        placement.position_corner(60.0, -1.0, 3.0, position)


@each_case
def test_the_peak_dials_corner_is_the_studys_at_each_fitted_limit_and_between_them(case):
    _, _, psi = _at(case)
    for limit, expected in (case["peak"] | case["between"]).items():
        found = placement.peak_corner(psi, case["sp"], case["sa"], case["N"], float(limit))
        assert found == pytest.approx(expected, rel=1e-9), limit


@each_case
def test_a_lower_limit_never_gives_a_larger_corner(case):
    _, _, psi = _at(case)
    corners = [placement.peak_corner(psi, case["sp"], case["sa"], case["N"], M) for M in np.linspace(1.5, 1.2, 13)]
    assert all(b <= a * (1 + 1e-12) for a, b in zip(corners, corners[1:]))


@pytest.mark.parametrize("limit", [1.19, 1.51, 2.0, float("nan")])
def test_the_peak_dial_goes_from_1_2_to_1_5_only(limit):
    with pytest.raises(ValueError, match="1.2 to 1.5"):
        placement.peak_corner(60.0, -1.0, -2.0, 3.0, limit)


def test_the_limits_the_peak_dial_was_fitted_at_are_listed():
    assert placement.LIMITS == (1.5, 1.4, 1.3, 1.2)


@each_case
def test_the_design_with_the_rules_corner_has_the_studys_gains_and_the_crossover_and_margin_asked_for(case):
    P, theta, _ = _at(case)
    C = placement.with_corner(P, case["wc"], theta, case["rule"], case["N"])
    gains = case["gains"]
    assert (C.Kp, C.Ki, C.Kd, C.Tf) == pytest.approx((gains["Kp"], gains["Ki"], gains["Kd"], gains["Tf"]), rel=1e-9)
    assert C.kind == gains["kind"] == "pidf"
    loop = complex(C.tf(1j * case["wc"])) * P
    assert abs(loop) == pytest.approx(1.0, rel=1e-9)
    assert degrees(np.angle(loop)) % 360 == pytest.approx(240.0, abs=1e-7)  # 60° above -180°


@each_case
def test_the_design_with_the_corner_of_equal_zeros_is_the_equal_zeros_design(case):
    P, theta, psi = _at(case)
    C = placement.with_corner(P, case["wc"], theta, placement.equal_zeros_corner(psi), case["N"])
    E = equal_zeros(P, case["wc"], theta, case["N"])
    assert (C.Kp, C.Ki, C.Kd, C.Tf) == pytest.approx((E.Kp, E.Ki, E.Kd, E.Tf), rel=1e-9)


def test_there_is_no_design_where_a_gain_would_be_negative_or_the_filter_uses_up_the_lead():
    P = complex(ct.tf([1], [1, 1, 0])(2j))
    theta = phase_needed(P, 60.0)
    assert placement.with_corner(P, 2.0, theta, 0.2, 3.0) is not None
    assert placement.with_corner(P, 2.0, theta, 3.5, 3.0) is None  # the proportional gain would be negative: kappa must be below N
    assert placement.with_corner(P, 2.0, theta, 0.0, 3.0) is None and placement.with_corner(P, 2.0, theta, -0.1, 3.0) is None
    assert placement.with_corner(P, 2.0, 75.0, 0.2, 3.0) is None  # 75° and the filter's 18.4° are more than two zeros give


def test_the_rules_design_on_the_books_motor_is_stable_with_less_load_error_than_equal_zeros():
    from plants import PLANTS

    from pidtuner import load_error
    L, _ = PLANTS["motor"]
    wc = 60.0
    P = complex(L(1j * wc))
    theta = phase_needed(P, 60.0)
    psi = theta + degrees(atan(1 / 3.0))
    _, phase_slope = placement.slopes(L, wc)
    C = placement.with_corner(P, wc, theta, placement.rule_corner(psi, phase_slope, 3.0), 3.0)
    E = equal_zeros(P, wc, theta, 3.0)
    assert check_loop(C, L, wc).stable and load_error(C, L) < load_error(E, L)


@pytest.mark.parametrize("name, inside", [("motor", True), ("lag3", True), ("delay", True), ("nmp", True), ("intdelay", True),
                                          ("unst", False), ("reson", False), ("osc", False)])
def test_the_class_is_no_right_half_plane_pole_and_a_gain_that_never_rises(name, inside):
    from plants import PLANTS
    assert placement.in_class(PLANTS[name][0]) is inside


def test_a_zero_that_turns_the_gain_up_takes_a_plant_out_of_the_class():
    rising = ct.tf([10, 1], [1, 1]) * ct.tf([1], [0.001, 1])  # the gain goes from 1 to 10 between 0.1 and 1 rad/s
    assert placement.in_class(ct.tf([1], [1, 1])) and not placement.in_class(rising)
    assert placement.in_class(ct.tf([10, 1], [1, 1, 0]))  # with an integrator the same zero only levels the gain
    assert placement.in_class(ct.tf([1.0], np.polymul([1.0, 0.0], [1.0, 0.6, 1.0])))  # an integrator hides a resonance's rise
