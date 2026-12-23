"""What robustness costs in load error.

The limit ``Ms`` on the peaks of S and T is the tuner's measure of robustness:
a higher limit gives less load error and a loop that is less robust.
:func:`trade_off` designs at several limits, so that the two can be weighed
before one is chosen. Garpinger, Hägglund & Åström (2014) study this trade-off
for PI and PID controllers.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .result import TunedPID
from .tune import _limit, pid_tune

__all__ = ["TradeOff", "trade_off"]

_LIMITS = (1.2, 1.4, 1.6, 1.8, 2.0)  # the range that Garpinger (2015) calls reasonable


@dataclass(frozen=True)
class TradeOff:
    """The designs of :func:`trade_off`, from the lowest limit to the highest.

    It is a sequence of the designs: ``len()``, indexing and iteration work.
    ``Ms_limit``, ``iae``, ``Ms`` and ``Mt`` are arrays with one value for each
    design, for a plot of the load error against the limit. ``skipped`` holds
    each limit that no design meets, with the tuner's explanation. ``print()``
    shows a table.
    """

    designs: tuple[TunedPID, ...]
    skipped: tuple[tuple[float, str], ...] = ()

    def __len__(self) -> int:
        return len(self.designs)

    def __getitem__(self, index):
        return self.designs[index]

    def __iter__(self):
        return iter(self.designs)

    @property
    def Ms_limit(self) -> np.ndarray:
        """The limit on the peaks of S and T that each design was found under."""
        return np.array([C.Ms_limit for C in self.designs])

    @property
    def iae(self) -> np.ndarray:
        """The load error of each design."""
        return np.array([C.iae for C in self.designs])

    @property
    def Ms(self) -> np.ndarray:
        """The peak of S of each design."""
        return np.array([C.Ms for C in self.designs])

    @property
    def Mt(self) -> np.ndarray:
        """The peak of T of each design."""
        return np.array([C.Mt for C in self.designs])

    def __str__(self) -> str:
        lines = [f"{'Ms limit':>8}  {'load error':>10}  {'Ms':>5}  {'Mt':>5}  {'margin':>7}  {'crossover':>10}  kind"]
        for C in self.designs:
            lines.append(f"{C.Ms_limit:>8.3g}  {C.iae:>10.4g}  {C.Ms:>5.2f}  {C.Mt:>5.2f}  {C.phase_margin:>6.1f}°  "
                         f"{C.wc:>10.4g}  {C.kind.upper()}")
        lines += [f"No design at Ms = {limit:g}: {why}" for limit, why in self.skipped]
        return "\n".join(lines)


def trade_off(L, kind, wc=None, pm=None, *, Ms=_LIMITS, **options) -> TradeOff:
    """Design at several limits on the peaks of S and T, to show what
    robustness costs in load error.

    Each design is that of :func:`~pidtuner.pid_tune` with one of the limits:
    the least load error with the peaks of S and T at most that limit. With
    ``wc`` the crossover is the same for all of them, and with ``pm`` the phase
    margin is at least that. Without ``wc`` each design has its own crossover.

    Parameters
    ----------
    L, kind, wc, pm
        As for :func:`~pidtuner.pid_tune`.
    Ms : sequence of float or float, optional
        The limits, each above 1 and at most 2. The default is 1.2, 1.4, 1.6,
        1.8 and 2.0.
    **options
        Passed to :func:`~pidtuner.pid_tune`: ``T``, ``filter_ratio``, and
        without ``wc`` the limits on the noise.

    Returns
    -------
    TradeOff
        The designs in the order of their limits, from the lowest. A limit
        that no design meets is in ``skipped``, with the reason.

    Raises
    ------
    ValueError
        If a limit is out of range, or if no limit has a design. Then the
        message is the tuner's for the highest limit.

    Notes
    -----
    The time is that of one design for each limit: about a second each for a
    PIDF with ``wc``, and a few seconds each without it.

    References
    ----------
    .. [1] Garpinger, O., Hägglund, T. & Åström, K. J. (2014). Performance and
       robustness trade-offs in PID control. Journal of Process Control 24(5),
       568-577.

    Examples
    --------
    >>> import control as ct
    >>> import pidtuner
    >>> L = ct.tf([1], [1, 4, 6, 4, 1])
    >>> found = pidtuner.trade_off(L, "PID", 0.8, Ms=(1.5, 1.7, 2.0))
    >>> print(" ".join(f"{C.iae:.2f}" for C in found))
    5.80 1.83 1.10
    """
    limits = sorted(_limit(float(M)) for M in np.atleast_1d(Ms))
    if not limits:
        raise ValueError("give at least one limit Ms")
    designs, skipped = [], []
    for limit in limits:
        try:
            designs.append(pid_tune(L, kind, wc, pm, Ms=limit, **options))
        except ValueError as error:
            skipped.append((limit, str(error)))
    if not designs:
        raise ValueError(skipped[-1][1])
    return TradeOff(tuple(designs), tuple(skipped))
