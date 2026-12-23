import doctest

import control as ct
import numpy as np
import pytest
from plants import T1A_EXAMPLES

import pidtuner
from pidtuner import pid_tune, tradeoff

# Four equal lags. With a crossover at 0.5 rad/s and a margin of 60 degrees, a PID needs peaks of about 1.4 or more.
L = ct.tf([1], [1, 4, 6, 4, 1])


def gains(C):
    return C.Kp, C.Ki, C.Kd, C.Tf


def test_each_design_is_the_tuners_at_that_limit():
    found = pidtuner.trade_off(L, "PID", 0.5, pm=60, Ms=(1.5, 2.0))
    assert [C.Ms_limit for C in found] == [1.5, 2.0]
    for C in found:
        assert gains(C) == pytest.approx(gains(pid_tune(L, "PID", 0.5, pm=60, Ms=C.Ms_limit)))


def test_a_higher_limit_gives_less_load_error_within_its_peaks():
    # At 0.8 rad/s the limit binds: the crossover is high for this plant.
    found = pidtuner.trade_off(L, "PID", 0.8, Ms=(1.5, 1.7, 2.0))
    errors = [C.iae for C in found]
    assert errors[0] > 2 * errors[1] > 2 * errors[2]
    assert all(max(C.Ms, C.Mt) <= 1.001 * C.Ms_limit for C in found)


def test_a_limit_above_what_the_least_load_error_needs_changes_nothing():
    # At 0.5 rad/s with a margin of 60 degrees the least load error has peaks of about 1.54.
    found = pidtuner.trade_off(L, "PID", 0.5, pm=60, Ms=(1.7, 2.0))
    assert found[1].iae == pytest.approx(found[0].iae, rel=1e-3)
    assert max(found[1].Ms, found[1].Mt) < 1.6


def test_a_limit_without_a_design_is_reported_and_not_raised():
    found = pidtuner.trade_off(L, "PID", 0.5, pm=60, Ms=(1.2, 1.6))
    assert [C.Ms_limit for C in found] == [1.6]
    ((limit, why),) = found.skipped
    assert limit == 1.2
    assert "at or below 1.2" in why  # the tuner's own explanation


def test_no_design_at_any_limit_raises_the_tuners_error_for_the_highest_limit():
    with pytest.raises(ValueError, match="at or below 1.3"):
        pidtuner.trade_off(L, "PID", 0.5, pm=60, Ms=(1.2, 1.3))


def test_the_limits_are_taken_in_rising_order():
    found = pidtuner.trade_off(L, "PID", 0.5, pm=60, Ms=(2.0, 1.5))
    assert [C.Ms_limit for C in found] == [1.5, 2.0]


def test_a_limit_out_of_range_is_refused():
    with pytest.raises(ValueError, match="above 1 and at most 2"):
        pidtuner.trade_off(L, "PID", 0.5, pm=60, Ms=(1.5, 2.5))


def test_one_limit_may_be_given_as_a_number():
    found = pidtuner.trade_off(L, "PID", 0.5, pm=60, Ms=1.6)
    assert [C.Ms_limit for C in found] == [1.6]


def test_without_limits_there_is_nothing_to_sweep():
    with pytest.raises(ValueError, match="at least one limit"):
        pidtuner.trade_off(L, "PID", 0.5, pm=60, Ms=())


def test_the_default_limits_span_the_reasonable_range():
    found = pidtuner.trade_off(L, "PI", 0.3)
    assert sorted([C.Ms_limit for C in found] + [limit for limit, _ in found.skipped]) == [1.2, 1.4, 1.6, 1.8, 2.0]


def test_without_a_crossover_the_search_finds_one_for_each_limit():
    found = pidtuner.trade_off(L, "PI", Ms=(1.4, 2.0))
    assert gains(found[1]) == pytest.approx(gains(pid_tune(L, "PI", Ms=2.0)))
    assert found[1].wc > found[0].wc and found[1].iae < found[0].iae


def test_other_arguments_go_to_the_tuner():
    found = pidtuner.trade_off(L, "PIDF", 0.5, pm=60, Ms=(2.0,), filter_ratio=10.0)
    assert gains(found[0]) == pytest.approx(gains(pid_tune(L, "PIDF", 0.5, pm=60, Ms=2.0, filter_ratio=10.0)))


def test_the_columns_are_arrays():
    found = pidtuner.trade_off(L, "PID", 0.5, pm=60, Ms=(1.2, 1.5, 2.0))
    assert len(found) == 2
    assert found.Ms_limit.tolist() == [1.5, 2.0]
    for name in ("iae", "Ms", "Mt"):
        assert np.array_equal(getattr(found, name), [getattr(C, name) for C in found])


def test_the_table_has_a_row_for_each_design_and_says_what_has_none():
    found = pidtuner.trade_off(L, "PID", 0.5, pm=60, Ms=(1.2, 1.5, 2.0))
    lines = str(found).splitlines()
    rows = [line for line in lines if line.strip().startswith(("1.5", "2"))]
    assert len(rows) == 2
    assert f"{found[0].iae:.4g}" in rows[0] and f"{found[1].iae:.4g}" in rows[1]
    assert any("1.2" in line and "no design" in line.lower() for line in lines)


def test_the_readmes_example_on_the_motor():
    p = T1A_EXAMPLES
    GP = ct.tf([p.Ka * p.Km], [p.J, p.B, 0])
    found = pidtuner.trade_off(GP, "PIDF", 50, pm=60, T=0.005)
    assert found.Ms_limit.tolist() == [1.4, 1.6, 1.8, 2.0] and [limit for limit, _ in found.skipped] == [1.2]
    assert found.iae == pytest.approx([0.4176, 0.3656, 0.3656, 0.3656], rel=2e-3)
    assert found.Mt == pytest.approx([1.30, 1.53, 1.53, 1.53], abs=0.01)
    free = pidtuner.trade_off(GP, "PIDF", 50, T=0.005, Ms=(1.4, 1.5, 1.7, 2.0))
    assert free.iae == pytest.approx([0.418, 0.0616, 0.0337, 0.0237], rel=5e-3)
    assert [C.phase_margin for C in free] == pytest.approx([60.2, 48.3, 39.3, 33.0], abs=0.1)


def test_the_example_in_the_documentation_runs():
    result = doctest.testmod(tradeoff)
    assert result.attempted >= 4 and result.failed == 0
