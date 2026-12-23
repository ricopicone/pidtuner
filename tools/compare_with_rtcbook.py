"""Check that pidtuner designs the same controllers as rtcbook 0.8.1.

pidtuner 0.1.0 was split from the rtcbook package (README.md, "History").
This script runs the same calls with both packages and compares the
controllers: the kind, the filter and the four gains must be equal exactly.
The reports, errors and warnings are compared too, with rtcbook's names
changed to pidtuner's. The plants are those of tests/plants.py.

In the root of the repository, run

    uv run --no-project --python 3.12 --with-editable . --with rtcbook==0.8.1 python tools/compare_with_rtcbook.py
"""
import sys
import warnings
from importlib.metadata import version
from pathlib import Path

import control as ct

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tests"))
from plants import PLANTS  # noqa: E402

import rtcbook  # noqa: E402

import pidtuner  # noqa: E402

RELEASE = "0.8.1"
OLD = {"pid_tune": rtcbook.pidtune, "simc": rtcbook.simc, "amigo": rtcbook.amigo}
NEW = {"pid_tune": pidtuner.pid_tune, "simc": pidtuner.simc, "amigo": pidtuner.amigo}

# (function, plant, positional arguments after the plant, keyword arguments)
CALLS = [
    # pid_tune with a crossover: the equations
    ("pid_tune", "motor", ("PIDF", 50.0), {}),
    ("pid_tune", "motor", ("PIDF", 50.0, 55.0), {}),
    ("pid_tune", "motor", ("PID", 50.0), {}),
    ("pid_tune", "motor", ("PI", 50.0), {}),  # no PI has the margin: an error
    ("pid_tune", "motor", ("PIDF", 50.0), {"placement": "fixed-ratios"}),
    ("pid_tune", "motor", ("PIDF", 50.0), {"placement": "fixed-ratios", "integral_ratio": 20.0, "filter_ratio": 2.7}),
    ("pid_tune", "motor", ("PIDF", 50.0), {"T": 0.005}),
    ("pid_tune", "motor-ss", ("PIDF", 50.0), {}),
    ("pid_tune", "lag1", ("PI", 1.0), {}),
    ("pid_tune", "lag1", ("PIDF", 1.0), {}),  # a simpler type comes back
    ("pid_tune", "lag4", ("PI", 0.3), {}),
    ("pid_tune", "lag4", ("PID", 0.5), {}),
    ("pid_tune", "intlag", ("PIDF", 20.0), {}),
    ("pid_tune", "delay", ("PID", 2.0), {}),
    ("pid_tune", "unst", ("PID", 3.0), {}),
    # pid_tune with a crossover and Ms: the least load error at the crossover
    ("pid_tune", "motor", ("PIDF", 50.0), {"Ms": 1.4}),
    ("pid_tune", "motor", ("PIDF", 50.0), {"T": 0.005, "Ms": 1.4}),
    ("pid_tune", "motor", ("PIDF", 50.0), {"pm": 60, "Ms": 1.4}),
    ("pid_tune", "motor", ("PIDF", 50.0), {"pm": 60, "placement": "least-error"}),
    ("pid_tune", "lag4", ("PID", 0.5), {"pm": 60, "Ms": 1.6}),
    ("pid_tune", "lag3", ("PI", 0.3), {"Ms": 1.6}),
    ("pid_tune", "dtl", ("PIDF", 0.3), {"Ms": 1.4}),
    # pid_tune without a crossover
    ("pid_tune", "lag4", ("PI",), {}),
    ("pid_tune", "lag4", ("PID",), {}),
    ("pid_tune", "lag4", ("PIDF",), {}),
    ("pid_tune", "lag4", ("PIDF",), {"filter_ratio": 5.0}),
    ("pid_tune", "nmp", ("PID",), {"Ms": 1.8}),
    ("pid_tune", "delay", ("PIDF",), {}),
    ("pid_tune", "motor", ("PIDF",), {}),  # the motor doesn't limit the gain: an error
    ("pid_tune", "motor", ("PIDF",), {"T": 0.005}),
    ("pid_tune", "motor", ("PIDF",), {"T": 0.005, "Ms": 1.7}),
    ("pid_tune", "motor", ("PI",), {"T": 0.005}),
    # limits on the noise, and the filter on the measurement
    ("pid_tune", "motor", ("PIDF",), {"T": 0.005, "Mn": 7}),
    ("pid_tune", "lag4", ("PIDF",), {"Mn": 5}),
    ("pid_tune", "motor", ("PIDF",), {"T": 0.005, "noise": 6}),
    ("pid_tune", "motor", ("PIDF",), {"T": 0.005, "noise": 6, "filter": "measurement"}),
    ("pid_tune", "lag4", ("PI",), {"T": 0.5, "noise": 0.3}),
    ("pid_tune", "lag4", ("PIDF",), {"H2": 1.6, "filter": "measurement"}),
    # the rules
    ("simc", "motor", ("PIDF",), {"T": 0.005}),
    ("simc", "motor", ("PIDF",), {"tau_c": 0.00625, "T": 0.005}),
    ("simc", "lag4", ("PI",), {}),
    ("simc", "lag4", ("PID",), {"improved": True}),
    ("simc", "lag2", ("PI",), {"delay": 0.5}),
    ("simc", "lag2", ("PIDF",), {"delay": 0.2, "N": 5.0}),
    ("simc", "intlag", ("PID",), {"tau_c": 0.05}),
    ("simc", "reson", ("PI",), {}),  # complex poles: an error
    ("amigo", "motor", ("PIDF",), {"T": 0.005}),
    ("amigo", "lag4", ("PI",), {}),
    ("amigo", "lag4", ("PID",), {}),
    ("amigo", "lag2", ("PID",), {"delay": 0.5}),
    ("amigo", "lag8", ("PIDF",), {"N": 20.0}),
    ("amigo", "unst", ("PI",), {}),  # unstable: an error
]


def plant(name):
    return ct.tf2ss(PLANTS["motor"][0]) if name == "motor-ss" else PLANTS[name][0]


def renamed(text):
    """rtcbook's text with the two names that differ in pidtuner."""
    return text.replace("pidtune", "pid_tune").replace("rtcbook's", "pidtuner's")


def run(function, P, args, kwargs):
    """The controller's parameters and the report, or the error, and the warnings."""
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        try:
            C = function(P, *args, **kwargs)
        except Exception as error:  # noqa: BLE001
            return ("error", type(error).__name__), str(error), [str(w.message) for w in caught]
    return (C.kind, C.filter, C.Kp, C.Ki, C.Kd, C.Tf), C.report(), [str(w.message) for w in caught]


def compare():
    """Run every call with both packages. The parameters must be equal; the
    texts are compared too, and reported."""
    different, other_text = [], []
    for name, key, args, kwargs in CALLS:
        call = f"{name}({key}, {', '.join([repr(a) for a in args] + [f'{k}={v!r}' for k, v in kwargs.items()])})"
        old, old_text, old_warnings = run(OLD[name], plant(key), args, kwargs)
        new, new_text, new_warnings = run(NEW[name], plant(key), args, kwargs)
        old_lines = [renamed(line) for line in [*old_text.splitlines(), *old_warnings]]
        new_lines = [*new_text.splitlines(), *new_warnings]
        if old != new:
            different.append(call)
        elif old_lines != new_lines:
            other_text.append(call)
        mark = "differs" if old != new else "same" if old_lines == new_lines else "same gains, other text"
        print(f"{mark:22s} {call}: {gains(new)}")
        if old != new:
            print(f"{'':22s} rtcbook: {gains(old)}")
        for line in old_lines:
            if line not in new_lines:
                print(f"{'':22s} only rtcbook:  {line}")
        for line in new_lines:
            if line not in old_lines:
                print(f"{'':22s} only pidtuner: {line}")
    return different, other_text


def gains(result):
    if result[0] == "error":
        return result[1]
    kind, filter, *numbers = result
    return f"{kind}{' (measurement)' if filter == 'measurement' else ''} " + " ".join(f"{x:.6g}" for x in numbers)


if __name__ == "__main__":
    print(f"pidtuner {pidtuner.__version__} and rtcbook {version('rtcbook')}\n")
    assert version("rtcbook") == RELEASE, f"this comparison is with rtcbook {RELEASE}"
    different, other_text = compare()
    print(f"\n{len(CALLS)} calls: {len(CALLS) - len(different)} with the same controller, {len(different)} with another. "
          f"{len(other_text)} of the same have another report, error or warning.")
    assert not different, f"other controllers than rtcbook {RELEASE}: {different}"
    assert not other_text, f"other reports, errors or warnings than rtcbook {RELEASE}: {other_text}"
    print("OK")
