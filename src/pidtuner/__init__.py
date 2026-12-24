"""PID tuning by published methods.

:func:`pid_tune` is the tuner. The parts it is made of can be used on their own:

- :mod:`~pidtuner.designs`: one short function per design method for a
  given crossover;
- :mod:`~pidtuner.crossover`: the least load error at a given crossover;
- :mod:`~pidtuner.optimal`: the least load error that a robust loop
  allows, for when no crossover is given;
- :mod:`~pidtuner.margins`: the analysis of a loop over all frequencies;
- :mod:`~pidtuner.tradeoff`: what robustness costs in load error;
- :mod:`~pidtuner.placement`: a rule for the integral zero at a given
  crossover, with two dials between load error and the peak of T. It is the
  one part that is not from a published paper: it comes from a study by the
  package's author that is not yet published;
- :mod:`~pidtuner.references`: the publications behind them.

:func:`simc` and :func:`amigo` tune by published rules instead, from a simple model that
:mod:`~pidtuner.models` reduces the plant to.

This package imports only numpy, scipy and control.
"""

from importlib.metadata import version as _version

from .controllers import PID
from .crossover import least_error_at
from .margins import LoopCheck, check_loop
from .models import Model, half_rule, step_model
from .optimal import least_error, load_error
from .references import REFERENCES, Reference
from .result import TunedPID
from .rules import amigo, simc
from .tradeoff import TradeOff, trade_off
from .tune import pid_tune

__version__ = _version("python-pidtuner")   # the name of the distribution on PyPI

__all__ = ["PID", "REFERENCES", "LoopCheck", "Model", "Reference", "TradeOff", "TunedPID", "__version__", "amigo", "check_loop",
           "half_rule", "least_error", "least_error_at", "load_error", "pid_tune", "simc", "step_model", "trade_off"]
