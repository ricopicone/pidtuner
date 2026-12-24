# Changelog

## 0.3.0 (2026-12-24)

- New: `pid_tune(L, "PIDF", wc, placement="rule")` puts the integral zero by a rule, for less load error than two equal zeros at the same crossover and margin. The gains still come from a formula.
- New: two dials for it. `position` goes from two equal zeros (0) to the rule (1). `Mt_aim` aims at a peak of T, from 1.2 to 1.5; it is an aim and not a limit.
- New: `pidtuner.placement` has the formulas: `rule_corner`, `position_corner`, `peak_corner`, `equal_zeros_corner`, `with_corner`, `slopes` and `in_class`.
- The rule and the dials are from a study by the package's author that is not yet published. They are the one part of the package that is not from a published paper. They are for a 60° margin, a filter ratio from 3 to 10 and a controller that adds 20° or more. `Mt_aim` passed its test at 1.5 and 1.4 and failed at 1.3 and 1.2.

## 0.2.0 (2026-12-23)

- New: `trade_off(L, kind, wc, pm, Ms=(...))` designs at several limits `Ms` and returns the designs, so that the load error can be weighed against robustness before a limit is chosen. It uses `pid_tune` for each limit and adds no new design method.

## 0.1.0 (2026-12-23)

- Split from rtcbook 0.8.1: the package is `rtcbook.tuning` as it is in rtcbook 0.8.1 on PyPI and in rtc-book/source at commit 882b8e8, folder `python/rtcbook`.
- `pidtune` is now `pid_tune`, and the modules of `rtcbook.tuning` are now those of `pidtuner`: `rtcbook.tuning.optimal` is `pidtuner.optimal`, for example.
- Nothing else changed.
- On PyPI the package is named `python-pidtuner`. The module you import is `pidtuner`.
