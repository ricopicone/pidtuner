"""pid_tune() with placement="rule": the placement rule and its two dials."""
import warnings
from math import atan, degrees

import pytest
from plants import PLANTS

from pidtuner import pid_tune, placement
from pidtuner.designs import phase_needed
from pidtuner.noise import hold_delay

MOTOR, WC = PLANTS["motor"][0], 50.0  # the controller must add 59.4° here


def _quiet(*args, **options):
    """The design, with any warning turned into an error."""
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        return pid_tune(*args, **options)


def _warned(*args, **options):
    """The design and the text of its warnings."""
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        C = pid_tune(*args, **options)
    return C, [str(w.message) for w in caught]


def _with(L, wc, corner, N=3.0):
    """The PIDF whose corner is ``corner(psi, phase_slope, gain_slope, N)``."""
    P = complex(L(1j * wc))
    theta = phase_needed(P, 60.0)
    gain_slope, phase_slope = placement.slopes(L, wc)
    return placement.with_corner(P, wc, theta, corner(theta + degrees(atan(1 / N)), phase_slope, gain_slope, N), N)


def _gains(C):
    return C.Kp, C.Ki, C.Kd, C.Tf


def _rule(psi, phase_slope, gain_slope, N):
    return placement.rule_corner(psi, phase_slope, N)


# The rule

def test_the_rule_gives_the_pidf_of_its_corner_with_the_crossover_and_margin_asked_for():
    C = _quiet(MOTOR, "PIDF", WC, placement="rule")
    assert _gains(C) == pytest.approx(_gains(_with(MOTOR, WC, _rule)), rel=1e-9)
    assert (C.kind, C.requested, C.placement, C.stable) == ("pidf", "pidf", "rule", True)
    assert C.phase_margin == pytest.approx(60.0, abs=0.01) and C.target_margin == 60.0


def test_the_rule_rejects_loads_better_than_equal_zeros_on_the_motor_at_the_cost_of_the_peak_of_T():
    rule, equal = _quiet(MOTOR, "PIDF", WC, placement="rule"), _quiet(MOTOR, "PIDF", WC)
    assert rule.iae < 0.5 * equal.iae
    assert equal.Mt < rule.Mt < 1.4 and rule.Ms == pytest.approx(equal.Ms, rel=0.01)


def test_the_report_names_the_rule_and_its_source():
    report = _quiet(MOTOR, "PIDF", WC, placement="rule").report()
    assert "Method: the integral corner by the placement rule, filter pole at 3 wc" in report
    assert "not yet published" in report and "Åström & Hägglund (1984)" in report


def test_the_rule_uses_the_filter_ratio_given():
    C = _quiet(MOTOR, "PIDF", WC, placement="rule", filter_ratio=10)
    assert _gains(C) == pytest.approx(_gains(_with(MOTOR, WC, _rule, 10.0)), rel=1e-9)
    assert C.Tf == pytest.approx(1 / (10 * WC))


def test_with_a_sample_period_the_rule_designs_for_the_plant_with_the_delay_of_sampling():
    T = 0.002
    C = _quiet(MOTOR, "PIDF", WC, placement="rule", T=T)
    assert _gains(C) == pytest.approx(_gains(_with(MOTOR * hold_delay(T), WC, _rule)), rel=1e-6)
    assert C.T == T and C.noise is not None


# The position dial

@pytest.mark.parametrize("position", [0.25, 0.5, 0.75])
def test_a_position_gives_the_pidf_of_the_dials_corner(position):
    C = _quiet(MOTOR, "PIDF", WC, placement="rule", position=position)
    expected = _with(MOTOR, WC, lambda psi, phase_slope, gain_slope, N: placement.position_corner(psi, phase_slope, N, position))
    assert _gains(C) == pytest.approx(_gains(expected), rel=1e-9)
    assert f"at position {position:g} between two equal zeros (0) and the placement rule (1)" in C.method


def test_position_0_is_two_equal_zeros_and_position_1_is_the_rule():
    assert _gains(_quiet(MOTOR, "PIDF", WC, placement="rule", position=0)) == pytest.approx(_gains(_quiet(MOTOR, "PIDF", WC)), rel=1e-9)
    assert _gains(_quiet(MOTOR, "PIDF", WC, placement="rule", position=1)) == pytest.approx(
        _gains(_quiet(MOTOR, "PIDF", WC, placement="rule")), rel=1e-12)


def test_towards_the_rule_the_load_error_falls_and_the_peak_of_T_rises_on_the_motor():
    designs = [_quiet(MOTOR, "PIDF", WC, placement="rule", position=p) for p in (0, 0.25, 0.5, 0.75, 1)]
    assert all(b.iae < a.iae and b.Mt > a.Mt for a, b in zip(designs, designs[1:]))
    assert designs[2].iae == pytest.approx(0.6 * designs[0].iae, rel=0.05)  # halfway: 0.60 of equal zeros' load error


# The peak dial

@pytest.mark.parametrize("aim", [1.5, 1.45, 1.4, 1.3])
def test_an_aim_gives_the_pidf_of_the_peak_dials_corner_and_a_peak_within_it_on_the_motor(aim):
    C = _quiet(MOTOR, "PIDF", WC, placement="rule", Mt_aim=aim)
    expected = _with(MOTOR, WC, lambda psi, phase_slope, gain_slope, N: placement.peak_corner(psi, phase_slope, gain_slope, N, aim))
    assert _gains(C) == pytest.approx(_gains(expected), rel=1e-9)
    assert C.Mt <= aim and f"for a peak of T of at most {aim:g} (an aim, not a limit)" in C.method
    assert not any("aimed at" in note for note in C.notes)


def test_a_higher_aim_gives_less_load_error_and_a_higher_peak_on_the_motor():
    designs = [_warned(MOTOR, "PIDF", WC, placement="rule", Mt_aim=aim)[0] for aim in (1.2, 1.3, 1.4, 1.5)]
    assert all(b.iae < a.iae and b.Mt > a.Mt for a, b in zip(designs, designs[1:]))


def test_a_peak_just_above_the_aim_is_noted_without_a_warning():
    C = _quiet(MOTOR, "PIDF", WC, placement="rule", Mt_aim=1.2)  # Mt comes out at 1.204
    assert 1.2 < C.Mt < 1.21
    assert any(note.startswith("Mt is 1.204, above the 1.2 aimed at") for note in C.notes)


def test_a_peak_more_than_5_percent_above_the_aim_is_a_warning():
    C, warned = _warned(MOTOR, "PIDF", WC, placement="rule", Mt_aim=1.2, filter_ratio=10)  # Mt comes out at 1.32
    assert C.Mt > 1.26
    assert any("Mt is 1.318, more than 5% above the 1.2 aimed at" in text and "Ms" in text for text in warned)
    assert any("aimed at" in note for note in C.notes)


# Where the rule doesn't apply

def test_below_20_degrees_of_phase_the_rule_gives_way_to_two_equal_zeros_with_a_warning():
    L, wc = PLANTS["lag2"][0], 12.649  # the controller must add 17.2°
    C, warned = _warned(L, "PIDF", wc, placement="rule")
    assert _gains(C) == pytest.approx(_gains(_quiet(L, "PIDF", wc)), rel=1e-12)
    assert any("a PIDF by the rule is for a controller that adds 20° or more, so this has two equal zeros" in text for text in warned)
    assert C.method.startswith("two equal zeros") and C.placement == "rule"


def test_a_design_of_the_rule_that_fails_the_checks_gives_way_to_two_equal_zeros_with_a_warning():
    L, wc = PLANTS["delay"][0], 14.131  # the rule's design has a second crossover with a 32° margin
    C, warned = _warned(L, "PIDF", wc, placement="rule")
    assert _gains(C) == pytest.approx(_gains(_warned(L, "PIDF", wc)[0]), rel=1e-12)
    assert any("a PIDF by the rule has only a 32.3° margin at its other crossover" in text and "so this has two equal zeros" in text
               for text in warned)


def test_when_no_pidf_passes_the_warning_names_both_and_the_design_is_simpler():
    L, wc = PLANTS["delay"][0], 113.046  # both the rule's design and two equal zeros are unstable
    with pytest.raises(ValueError, match="a PIDF by the rule gives an unstable closed loop; "
                                         "a PIDF with two equal zeros gives an unstable closed loop"):
        _warned(L, "PIDF", wc, placement="rule")


def test_a_pi_that_would_do_is_still_noted_with_the_rule():
    L, wc = PLANTS["lag3"][0], 0.3
    assert any("a PI would also meet the margin" in note for note in _warned(L, "PIDF", wc)[0].notes)
    assert any("a PI would also meet the margin" in note for note in _warned(L, "PIDF", wc, placement="rule")[0].notes)


def test_a_plant_outside_the_class_is_noted():
    C = _quiet(PLANTS["reson"][0], "PIDF", 3.0, placement="rule")  # its gain rises to the resonance
    assert any("the rule was fitted and tested on plants with no right-half-plane pole and a gain that never rises with frequency, "
               "and L is not one" in note for note in C.notes)
    assert not any("fitted and tested" in note for note in _quiet(MOTOR, "PIDF", WC, placement="rule").notes)


# What is refused

@pytest.mark.parametrize("kind", ["PI", "PID"])
def test_the_rule_is_for_a_pidf(kind):
    with pytest.raises(ValueError, match="placement='rule' is for a PIDF"):
        pid_tune(MOTOR, kind, WC, placement="rule")


def test_the_rule_is_for_a_margin_of_60_degrees():
    with pytest.raises(ValueError, match="placement='rule' is for a phase margin of 60°"):
        pid_tune(MOTOR, "PIDF", WC, 45, placement="rule")
    assert _quiet(MOTOR, "PIDF", WC, 60, placement="rule").Kp == _quiet(MOTOR, "PIDF", WC, placement="rule").Kp


@pytest.mark.parametrize("filter_ratio", [2.9, 10.5])
def test_the_rule_is_for_filter_ratios_from_3_to_10(filter_ratio):
    with pytest.raises(ValueError, match="placement='rule' is for a filter_ratio from 3 to 10"):
        pid_tune(MOTOR, "PIDF", WC, placement="rule", filter_ratio=filter_ratio)


@pytest.mark.parametrize("placement_given", [None, "equal-zeros", "fixed-ratios", "least-error"])
@pytest.mark.parametrize("dial", [dict(position=0.5), dict(Mt_aim=1.4)])
def test_a_dial_goes_only_with_the_rule(placement_given, dial):
    with pytest.raises(ValueError, match=f"{next(iter(dial))} applies only to placement='rule'"):
        pid_tune(MOTOR, "PIDF", WC, placement=placement_given, **dial)


def test_the_dials_need_a_crossover():
    with pytest.raises(ValueError, match="position applies only to a design for a given crossover"):
        pid_tune(MOTOR, "PIDF", position=0.5)
    with pytest.raises(ValueError, match="Mt_aim applies only to a design for a given crossover"):
        pid_tune(MOTOR, "PIDF", Mt_aim=1.4)


def test_only_one_dial_at_a_time():
    with pytest.raises(ValueError, match="give position or Mt_aim, not both"):
        pid_tune(MOTOR, "PIDF", WC, placement="rule", position=0.5, Mt_aim=1.4)


@pytest.mark.parametrize("position", [-0.1, 1.1, float("nan")])
def test_a_position_outside_0_to_1_is_refused(position):
    with pytest.raises(ValueError, match="position goes from 0"):
        pid_tune(MOTOR, "PIDF", WC, placement="rule", position=position)


@pytest.mark.parametrize("aim", [1.1, 1.6, float("nan")])
def test_an_aim_outside_1_2_to_1_5_is_refused(aim):
    with pytest.raises(ValueError, match="Mt_aim goes from 1.2 to 1.5"):
        pid_tune(MOTOR, "PIDF", WC, placement="rule", Mt_aim=aim)


def test_a_limit_on_the_peaks_does_not_go_with_the_rule():
    with pytest.raises(ValueError, match="Ms with wc asks for the least load error"):
        pid_tune(MOTOR, "PIDF", WC, placement="rule", Ms=1.4)
