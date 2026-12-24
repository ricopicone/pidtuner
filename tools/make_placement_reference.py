"""Make ``tests/data/placement_reference.json``: what the placement rule and
its two dials give on the package's test plants, computed with the code of the
study that fitted and tested them.

The study's code is not part of this package (its repository is private for
now), so this script is here for the record and for whoever has both. Run it
in the study's folder, with rtcbook 0.7.1, scipy and matplotlib installed, and
give the package's ``tests`` folder:

    python make_placement_reference.py /path/to/pidtuner/tests > placement_reference.json

``tests/test_placement.py`` then holds ``pidtuner.placement`` to those values.
"""
import hashlib
import json
import sys
from pathlib import Path

import importlib.util

sys.path.insert(0, ".")

import control as ct  # noqa: E402
import numpy as np  # noqa: E402

import dials  # noqa: E402
import family as family_module  # noqa: E402
import second  # noqa: E402
import third  # noqa: E402
from rule_eval import kappa_of  # noqa: E402

_spec = importlib.util.spec_from_file_location("package_plants", Path(sys.argv[1]) / "plants.py")  # the package's test plants
_module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_module)
PLANTS = _module.PLANTS

third_rule = json.loads(Path("third-rule.json").read_text())
fourth_rule = json.loads(Path("fourth-rule.json").read_text())
extra = {
    "intres": ct.tf([1.0], np.polymul([1.0, 0.0], [1.0, 0.6, 1.0])),          # an integrator with a resonance (damping 0.3)
    "lagres": ct.tf([1.0], np.polymul([1.0, 1.0], [0.04, 0.12, 1.0])),         # a lag with a resonance above it
}
plants = {name: P for name, (P, _) in PLANTS.items()} | extra
out = []
for name, P in plants.items():
    if not second.in_class(P):
        continue
    corners = np.abs(np.concatenate([np.roots(P.num[0][0]), np.roots(P.den[0][0])]))
    corners = corners[corners > 1e-9]
    middle = float(np.exp(np.mean(np.log(corners)))) if len(corners) else 1.0
    for wc in middle * np.array([0.5, 1.0, 2.0, 4.0]):
        for N in (3.0, 10.0):
            fam = family_module.Family(P, float(wc), 60.0, N)
            if fam.empty or fam.theta < 20.0:
                continue
            record = dict(psi=fam.psi, sp=fam.sp, sa=fam.sa, k=fam.k, b=fam.b, N=N, theta=fam.theta)
            k3, k4 = third.kappa3(third_rule, record), dials.kappa_equal(record)
            if k4 is None:
                continue
            C = fam.member(k3 * fam.k)
            out.append(dict(plant=name, num=[float(x) for x in P.num[0][0]], den=[float(x) for x in P.den[0][0]], wc=float(wc), N=N,
                            theta=fam.theta, psi=fam.psi, sp=fam.sp, sa=fam.sa, k=fam.k,
                            equal=k4, rule=k3, capped=bool(record["sp"] < third_rule["cap"]["below"] and third.cap(third_rule, record) < kappa_of(third_rule["first"], record)),
                            position={f"{lam:g}": dials.kappa_position(third_rule, record, lam) for lam in (0.25, 0.5, 0.75)},
                            peak={f"{M:g}": dials.kappa_peak(fourth_rule, record, M) for M in dials.LIMITS},
                            between={"1.45": dials.kappa_between(fourth_rule, record, 1.45), "1.25": dials.kappa_between(fourth_rule, record, 1.25)},
                            gains=dict(Kp=C.Kp, Ki=C.Ki, Kd=C.Kd, Tf=C.Tf, kind=C.kind)))
sha = lambda name: hashlib.sha256(Path(name).read_bytes()).hexdigest()  # noqa: E731
print(json.dumps(dict(source="pidtuner-paper/study at commit 6e3cb87: third.kappa3, dials.kappa_peak, dials.kappa_between, dials.kappa_position, family.Family",
                      third_rule_sha256=sha("third-rule.json"), fourth_rule_sha256=sha("fourth-rule.json"), pm=60.0, cases=out), indent=1))
