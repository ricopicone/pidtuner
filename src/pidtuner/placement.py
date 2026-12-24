"""Where a PIDF's integral zero goes at a given crossover: a rule and two dials.

A crossover ``wc``, a phase margin and a filter pole at ``N wc`` fix two of a
PIDF's three gains. In the form ``k (1 + 1/(s Ti) + s Td)/(Tf s + 1)`` the
gain ``k`` is then the same for every controller that meets them, and what is
left is one number. Here it is the integral corner over the crossover,
``kappa = 1/(wc Ti)``. Two equal zeros
(:func:`pidtuner.designs.equal_zeros`) are one choice of it. They give
low peaks of S and T, and a large load error where the controller must add
much phase.

This module has three other choices. Each is a closed form in numbers the
designer already has: the lead ``psi`` that the two zeros must supply (the
phase the controller adds, plus the filter's lag ``atan(1/N)``), and the
slopes of the plant's phase and gain at the crossover (:func:`slopes`).

- :func:`rule_corner` is a rule fitted to the *target*: among the allowed
  controllers, the one with the least load error whose peak of T is at most
  1.4, or at most its peak of S where that is higher.
- :func:`position_corner` is a dial between equal zeros (0) and the rule (1).
  It has no constant of its own.
- :func:`peak_corner` is a dial by the peak of T to aim at, from 1.2 to 1.5.

A controller is *allowed* if the closed loop is stable, ``wc`` is the highest
crossover with the loop gain at most 0.7 from ``2 wc`` up, and any lower
crossover has the phase margin too. These are the conditions of the search in
:mod:`pidtuner.crossover`.

:func:`with_corner` makes the controller from a corner, and
:func:`pidtuner.pid_tune` does all of it with ``placement="rule"``.

**Where they come from, and what was tested.** The rule and the dials are from
a study by this package's author (2026, not yet published). The rule and the
peak dial were each fitted on one set of random plants, and all three were
then tested once on new random plants that no fit had used. All of it is for a
phase margin of 60 degrees, filters from ``N = 3`` to 10, a controller that
must add 20 degrees or more, and plants with no pole in the right half-plane
and a gain that never rises with frequency (:func:`in_class`).

- The rule: on 3,442 test cases of 470 new plants, 18 of its designs were
  not allowed, and its load error was a median 7% to 9% above the target's.
- The position dial: on 3,231 cases of 461 further new plants, every design
  between the ends was allowed. From each step to the next towards the
  rule, the load error never rose and the peak of T never fell in 97.5% to
  99.4% of a test set's cases. The exceptions all need less than 50 degrees
  of lead. Halfway, the load error was a median 0.64 to 0.72 of equal zeros'.
  The dial promises no particular peak.
- The peak dial met its pass mark at 1.5 and 1.4: the peak was within 5% of
  the limit in 94.8% to 98.8% of a set's cases, and the load error a median
  3% to 8% above the least that the limit allows. **It failed at 1.3 and
  1.2**: at 1.3 only 63.7% of its designs for integrators with a resonance
  were within 5% of the limit. Below 1.4, check ``Mt`` of what comes out, or
  use the search (``pid_tune(L, kind, wc, pm, Ms=...)``), whose limit holds.
  Between the four limits the corner is interpolated, which was not tested.

A fit is not a guarantee, so check every design
(:func:`pidtuner.margins.check_loop`); ``pid_tune`` does.
"""

from __future__ import annotations

from math import atan, cos, degrees, exp, hypot, log, radians, sin, tan

import numpy as np

from .controllers import PID
from .margins import _coefficients, _scale, as_tf

__all__ = ["FILTERS", "LIMITS", "MARGIN", "MIN_PHASE", "equal_zeros_corner", "in_class", "peak_corner", "position_corner",
           "rule_corner", "slopes", "with_corner"]

LIMITS = (1.5, 1.4, 1.3, 1.2)  # on the peak of T, that the peak dial was fitted at
MIN_PHASE = 20.0  # degrees: the rule and the dials were fitted and tested where the controller adds this much or more
MARGIN = 60.0  # degrees: the phase margin they are for
FILTERS = (3.0, 10.0)  # the filter ratios N they are for, from the least to the most

# The rule. The first part is fitted to the target; the factor moves the design back from the edge of what the checks allow.
_FIRST = dict(factor=0.65, constants=(-1.26745984553757, -0.1960544094481939, -0.6908548752705795),
              phase_slope=(-1.67123650325584, -0.10354919373685371))
# The cap, for a plant whose phase is steep at the crossover (a resonance or a delay near it).
_CAP = dict(factor=0.575, constants=(0.8044233512444141, 0.5438769808359536, -1.3298035858985668), below=-1.5)

# The peak dial: for each limit a factor, the ranges the slopes are held in, and the constants of the terms
# 1, u, s, s^2, u s, u^2, u s^2, s^3, u^2 s, a, a s, n, n s (u = psi/90, s and a the slopes of phase and gain, n = 1/N).
_PEAK = {
    1.5: dict(factor=0.8, phase_slope=(-2.756177399061269, -0.0348828819268917), gain_slope=(-2.582204930887431, -1.2455892554020138),
              constants=(-0.5816213223607183, -6.046456815810651, 1.2894588536604048, 0.029958252099003074, -6.271260676057706,
                         3.916002360943298, -0.6875054540534995, -0.036195387138222124, 4.784868461765472, -0.6881051052200872,
                         0.22301702397750367, 0.7436079371065429, 0.04292098174195152)),
    1.4: dict(factor=0.75, phase_slope=(-2.756177399061269, -0.0348828819268917), gain_slope=(-2.582204930887431, -1.2455892554020138),
              constants=(-1.6849867504138696, -6.23831879995084, 0.20472143821325364, -0.48351711524154906, -5.964096553005588,
                         4.401314482347413, -0.4386692750579912, -0.0891234406431517, 5.385879487886515, -0.9720962125032407,
                         0.245868448777153, 1.012661205222929, 0.07109325213867385)),
    1.3: dict(factor=0.85, phase_slope=(-2.6686354073457172, -0.0348828819268917), gain_slope=(-2.5838940447481105, -1.2493434914433608),
              constants=(-3.506787834452437, -8.950861976113188, -3.15807517548917, -2.7813276057504566, -5.979672387941558,
                         7.746557318875385, 0.7982160627317973, -0.3282444296839645, 8.254208425629555, -1.2980724366211533,
                         0.5148707308395555, 2.439999569191914, 1.0565389478761382)),
    1.2: dict(factor=0.9, phase_slope=(-2.317257500072429, -0.0348955777417289), gain_slope=(-2.603828711810247, -1.2706442296292095),
              constants=(-3.437817293961572, -5.645143617305572, -1.111599258679076, -1.485379951296718, -3.1347504820722296,
                         5.813968487266563, -0.15635517691622805, -0.04107101797918929, 6.471312850312212, -0.419933011710927,
                         1.933044278280452, 1.895396468334786, 0.393281407739604)),
}
_RISE = 1e-6  # the gain may exceed the lowest value before it by this much (numerical noise)


def slopes(L, wc: float) -> tuple[float, float]:
    """The slopes of the plant's gain and of its phase at ``wc`` (rad/s), each
    against the logarithm of frequency: ``d ln|L|/d ln w`` and
    ``d arg L/d ln w`` (radians).

    An integrator has a gain slope of -1 and a phase slope of 0. A delay
    ``tau`` adds ``-wc tau`` to the phase slope, and a resonance near the
    crossover makes it steep. Both are exact, from the derivative of the
    transfer function: ``s L'(s)/L(s)`` at ``s = j wc`` is the gain slope plus
    ``j`` times the phase slope.
    """
    num, den = (_scale(c, wc) for c in _coefficients(as_tf(L, wc)))
    slope = _log_slope(num) - _log_slope(den)
    return float(slope.real), float(slope.imag)


def _log_slope(c: np.ndarray) -> complex:
    """``d ln c(s)/d ln s`` at ``s = j``."""
    return 1j * np.polyval(np.polyder(c), 1j) / np.polyval(c, 1j)


def in_class(L) -> bool:
    """Whether ``L`` is one of the plants the rule and the dials were fitted
    and tested on: no pole in the right half-plane, and a gain that never
    rises with frequency.

    An integrator, lags, a delay (as a Pade approximation) and a
    right-half-plane zero keep a plant in the class. A resonance does if the
    rest of the plant falls fast enough that the gain has no rise at it. A
    zero in the left half-plane that turns the gain up takes a plant out.
    """
    num, den = _coefficients(as_tf(L, 1.0))
    poles = np.roots(den)
    if np.any(poles.real > 1e-9):
        return False
    roots = np.concatenate([np.roots(num), poles])
    corners = np.abs(roots)[np.abs(roots) > 1e-9]
    low, high = (corners.min() * 1e-4, corners.max() * 1e2) if len(corners) else (1e-4, 1e4)
    grid = [np.geomspace(low, high, 20001)]
    for root in roots:  # dense where a light resonance or notch turns the gain fast
        if abs(root.imag) > 0 and abs(root.real) < 0.5 * abs(root):
            grid.append(abs(root.imag) + abs(root.real) * np.linspace(-10, 10, 401))
    w = np.unique(np.concatenate(grid))
    w = w[w > 0]
    gain = np.abs(np.polyval(num, 1j * w) / np.polyval(den, 1j * w))
    return bool(np.max(gain / np.minimum.accumulate(gain)) <= 1 + _RISE)


def equal_zeros_corner(psi: float) -> float:
    """The corner ``1/(wc Ti)`` of two equal zeros (Ti = 4 Td) that supply the
    lead ``psi`` (degrees): ``tan(45 - psi/2)/2``.

    It is eq. 11 of Åström & Hägglund (1984) with ``alpha = 4``, as in
    :func:`pidtuner.designs.equal_zeros`. It falls to zero as the lead
    nears 90 degrees, which is why equal zeros reject loads slowly there.
    """
    return tan(radians(45.0 - psi / 2.0)) / 2.0


def rule_corner(psi: float, phase_slope: float, filter_ratio: float) -> float:
    """The rule's corner ``1/(wc Ti)``, for the lead ``psi`` (degrees), the
    slope of the plant's phase at the crossover (:func:`slopes`) and the
    filter pole at ``filter_ratio`` times the crossover::

        kappa1 = 0.183 exp(-0.196 psi/90 - 0.691 sp)     sp held within -1.671 and -0.104
        kappa2 = 1.285 k^0.544 (-sp)^-1.330              k = sqrt(1 + 1/N^2) cos(psi)

    The corner is ``kappa1`` where the slope ``sp`` is -1.5 or more, and the
    smaller of the two where it is below -1.5. ``kappa2`` is a cap for plants
    whose phase is steep at the crossover: without it, most of the rule's
    designs for integrators with a resonance were not allowed.
    """
    first = _first(psi, phase_slope)
    return min(first, _cap(psi, phase_slope, filter_ratio)) if phase_slope < _CAP["below"] else first


def _first(psi, phase_slope) -> float:
    c = _FIRST["constants"]
    return _FIRST["factor"] * exp(c[0] + c[1] * psi / 90.0 + c[2] * _held(phase_slope, _FIRST["phase_slope"]))


def _cap(psi, phase_slope, filter_ratio) -> float:
    c = _CAP["constants"]
    k = hypot(1.0, 1.0 / filter_ratio) * cos(radians(psi))
    return _CAP["factor"] * exp(c[0] + c[1] * log(k) + c[2] * log(-phase_slope))


def _held(x: float, ends) -> float:
    return min(max(x, ends[0]), ends[1])


def position_corner(psi: float, phase_slope: float, filter_ratio: float, position: float) -> float:
    """The corner at ``position`` between two equal zeros (0) and the rule
    (1)::

        kappa = equal_zeros_corner^(1 - position) * rule_corner^position

    Towards the rule the load error falls and the peak of T rises. Where the
    lead is small the two ends are close, or even in the other order, and the
    dial does little.
    """
    if not 0.0 <= position <= 1.0:
        raise ValueError("position goes from 0 (two equal zeros) to 1 (the rule)")
    return equal_zeros_corner(psi) ** (1.0 - position) * rule_corner(psi, phase_slope, filter_ratio) ** position


def peak_corner(psi: float, phase_slope: float, gain_slope: float, filter_ratio: float, limit: float) -> float:
    """The corner that aims at a peak of T of at most ``limit``, from 1.2 to
    1.5, with the least load error.

    At each limit of :data:`LIMITS` the corner is a factor times the
    exponential of a polynomial with 13 terms in ``psi/90``, the two slopes
    (each held in the range of the fit) and ``1/N``. The rule's cap applies
    where the phase is steep, and a lower limit never gives a larger corner
    than a higher one. Between two of the limits the logarithm of the corner
    is interpolated.

    The limit is an aim. In the test it was met within 5% in 94.8% to 98.8%
    of the cases at 1.5 and 1.4, and less often below (see the module's
    text).
    """
    lowest, highest = min(LIMITS), max(LIMITS)
    if not lowest <= limit <= highest:
        raise ValueError(f"the peak dial goes from {lowest:g} to {highest:g}")
    corners, above = {}, None
    for fitted in sorted(LIMITS, reverse=True):
        kappa = _form(_PEAK[fitted], psi, phase_slope, gain_slope, filter_ratio)
        if phase_slope < _CAP["below"]:
            kappa = min(kappa, _cap(psi, phase_slope, filter_ratio))
        corners[fitted] = above = kappa if above is None else min(kappa, above)
    ascending = sorted(LIMITS)
    for low, high in zip(ascending, ascending[1:]):
        if low <= limit <= high:
            t = (limit - low) / (high - low)
            return exp((1.0 - t) * log(corners[low]) + t * log(corners[high]))
    raise AssertionError("unreachable")


def _form(part: dict, psi, phase_slope, gain_slope, filter_ratio) -> float:
    u, n = psi / 90.0, 1.0 / filter_ratio
    s, a = _held(phase_slope, part["phase_slope"]), _held(gain_slope, part["gain_slope"])
    terms = (1.0, u, s, s * s, u * s, u * u, u * s * s, s ** 3, u * u * s, a, a * s, n, n * s)
    return part["factor"] * exp(sum(c * x for c, x in zip(part["constants"], terms)))


def with_corner(P: complex, wc: float, theta: float, kappa: float, filter_ratio: float) -> PID | None:
    """The PIDF with the integral corner ``kappa = 1/(wc Ti)`` that gives the
    plant value ``P`` a crossover at ``wc`` and the phase ``theta`` (degrees)
    there, with its filter pole at ``filter_ratio * wc``.

    With ``n = 1/filter_ratio`` and the plant's gain and the crossover scaled
    to 1, the controller ``p + i/s + d s/(n s + 1)`` has the phase ``theta``
    and the gain 1 at the crossover if::

        d = (1 + n^2)(sin(theta) + i),    p = cos(theta) - n (sin(theta) + i)

    and ``i = kappa k`` with ``k = cos(theta) - n sin(theta)``, the gain of
    the standard form. This is the angle condition of Åström & Hägglund
    (1984), eq. 9, with the filter's lag and attenuation made up for, as in
    :func:`pidtuner.designs.equal_zeros`.

    Returns None where no such PIDF has three positive gains: outside the
    range of ``theta`` that two zeros and the filter cover, for a corner of
    zero or less, and for a corner of ``filter_ratio`` or more (the
    proportional gain would be negative).
    """
    n = 1.0 / filter_ratio
    lag = degrees(atan(n))
    if not lag - 90.0 < theta < 90.0 - lag:
        return None
    th = radians(theta)
    i = kappa * (cos(th) - n * sin(th))
    if not max(0.0, -sin(th)) < i < cos(th) / n - sin(th):
        return None
    p, d, gain = cos(th) - n * (sin(th) + i), (1.0 + n * n) * (sin(th) + i), abs(P)
    return PID(p / gain, i * wc / gain, d / (wc * gain), n / wc, "pidf")
