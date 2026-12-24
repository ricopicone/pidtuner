# Changelog

## 0.2.0 (2026-12-23)

- New: `trade_off(L, kind, wc, pm, Ms=(...))` designs at several limits `Ms` and returns the designs, so that the load error can be weighed against robustness before a limit is chosen. It uses `pid_tune` for each limit and adds no new design method.

## 0.1.0 (2026-12-23)

- Split from rtcbook 0.8.1: the package is `rtcbook.tuning` as it is in rtcbook 0.8.1 on PyPI and in rtc-book/source at commit 882b8e8, folder `python/rtcbook`.
- `pidtune` is now `pid_tune`, and the modules of `rtcbook.tuning` are now those of `pidtuner`: `rtcbook.tuning.optimal` is `pidtuner.optimal`, for example.
- Nothing else changed.
- On PyPI the package is named `python-pidtuner`. The module you import is `pidtuner`.
