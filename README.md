# pidtuner

`pidtuner` designs PI, PID and PIDF controllers in Python, by methods from the literature.

- `pidtuner.pid_tune()` designs a controller for a crossover frequency and a phase margin, or finds the one with the least load error that a robust loop allows.
- At a given crossover, a rule for the integral zero lowers the load error, and two dials trade load error against the peak of T. This is the one part that is not from the literature yet.
- `pidtuner.simc()` and `pidtuner.amigo()` tune by two published rules, SIMC and AMIGO.
- Every design is checked over all frequencies, and its report names the method and its sources.

It needs Python 3.10 or later, with numpy, scipy and [python-control](https://python-control.readthedocs.io) 0.10.1 or later.

## Install

```
pip install python-pidtuner
```

With uv, the command is `uv add python-pidtuner`.

On PyPI the package is named `python-pidtuner`, and the module you import is `pidtuner`. PyPI does not allow the name `pidtuner`, because it is too close to the name of another project.

To work on the package itself, install it from a clone:

```
git clone https://github.com/ricopicone/pidtuner.git
cd pidtuner
pip install -e .
```

With uv, the last command is `uv pip install -e .`.

## Tuning a PID controller

`pidtuner.pid_tune()` designs a controller for the continuous loop `L` (plant times sensor). `kind` is `"PI"`, `"PID"` or `"PIDF"` (a PID with a filtered derivative). There are three ways to use it:

- `pid_tune(L, kind, wc, pm=60)`: the loop crosses 0 dB at `wc` rad/s with a phase margin of `pm` degrees.
- `pid_tune(L, kind, wc, Ms=1.4)`: the controller has the least load error (IAE) that is possible with a crossover at `wc` and a robust loop. The peaks of the sensitivity functions S and T are at most `Ms`.
- `pid_tune(L, kind, Ms=1.4)`: the same, and the search also finds the best crossover. You can also limit the measurement noise in the output.

If a program will run the controller, give its sample period in seconds as `T`, in any of them.

### With a crossover

The plant in the examples is a motor with its amplifier: `GP` is the motor's position in radians from the amplifier's input in volts.

```python
import control as ct
import numpy as np
import pidtuner

GP = ct.tf([0.06 * 0.0698], [1.1e-5, 5.336838761194645e-6, 0])   # motor position from voltage
C = pidtuner.pid_tune(GP, "PIDF", 50)      # crossover at 50 rad/s, 60 degree margin
print(C)
print(C.report())
T = ct.feedback(C.tf * GP, 1)              # C.tf is the controller's transfer function
```

This prints:

```text
PIDF: Kp = 1.42772, Ki = 3.85786, Kd = 0.127377, Tf = 0.00666667
Asked for a PIDF, got a PIDF: the controller must add 59.4° at 50 rad/s.
Crossover 50 rad/s, phase margin 60.0°, Ms 1.25, Mt 1.19, stable
The loop goes unstable if its gain falls by a factor of 22.2.
Fast noise: a sudden measurement error of 1 moves the output by 20.5 (Mn)
Note: Åström (2002) gives about 50° as the most lead to expect from derivative action, and this needs 59.4°; watch the measurement noise
Method: two equal zeros (Ti = 4 Td), filter pole at 3 wc
Sources: Åström & Hägglund (1984), eqs. 9-12; Ziegler & Nichols (1942)
```

- If the type you ask for can't give the margin at `wc` but a simpler one can, you get the simpler one and a warning.
- If no type can, the `ValueError` says why.
- A warning also tells you when the peak sensitivity Ms is above 2, which means the loop is sensitive to errors in the plant model.
- `C.phase_margin`, `C.Ms`, `C.Mt`, `C.Mn`, `C.gain_up`, `C.gain_down` and `C.crossovers` hold the numbers in the report, and `C.references` the publications.
- `placement="fixed-ratios"` uses the rule of rtcbook 0.2.0: the integral zero is at `wc/10`. The default makes the two zeros equal.

### A rule for the integral zero, and two dials

*Not in a release yet: version 0.2.0 on PyPI does not have this. To try it, install from a clone, as above.*

Two equal zeros keep the peaks of S and T low. They also leave much load error where the controller must add a lot of phase. `placement="rule"` puts a PIDF's integral zero by a rule instead. The gains still come from a formula: it uses the plant's gain and phase at the crossover, and the slope of its phase there.

```python
C = pidtuner.pid_tune(GP, "PIDF", 50)                                  # load error 0.259, Mt 1.19
C = pidtuner.pid_tune(GP, "PIDF", 50, placement="rule")                # load error 0.113, Mt 1.28
C = pidtuner.pid_tune(GP, "PIDF", 50, placement="rule", position=0.5)  # load error 0.155, Mt 1.21
C = pidtuner.pid_tune(GP, "PIDF", 50, placement="rule", Mt_aim=1.5)    # load error 0.101, Mt 1.38
```

- All four have the crossover and the 60° margin exactly, and the peak of S hardly moves (1.25 to 1.26). What the rule spends is the peak of T.
- `position` is a dial from two equal zeros (0) to the rule (1).
- `Mt_aim` is a dial by the peak of T to aim at, from 1.2 to 1.5. It is an aim and not a limit. The report gives the peak that came out, with a note if it is above the aim and a warning if it is more than 5% above. For a limit that holds, use `Ms`, as in the next section.
- The rule and the dials are for a PIDF, a margin of 60°, a `filter_ratio` from 3 to 10, and a controller that must add 20° or more. Below 20°, or if the rule's design fails the checks, you get two equal zeros and a warning.
- **This is the one method in the package that is not from a published paper.** The rule and the dials come from a study by the package's author that is not yet published. They were tested once on random plants that no fit had used, all with no pole in the right half-plane and a gain that never rises with frequency. The rule and the `position` dial passed their tests. `Mt_aim` passed at 1.5 and 1.4 and failed at 1.3 and 1.2, so below 1.4 read the peak that comes out. [The method note](https://github.com/ricopicone/pidtuner/blob/main/docs/pid-tuning.md#pidf-by-the-placement-rule-and-its-two-dials) has the formulas and the test results.

### The least load error at a crossover

The design above follows a fixed rule. It is simple, but it can leave much load error. If you give `Ms` too, the tuner looks for the best design at your crossover:

```python
C = pidtuner.pid_tune(GP, "PIDF", 50, T=0.005)          # load error 1.54, margin 60.0°
C = pidtuner.pid_tune(GP, "PIDF", 50, T=0.005, Ms=1.4)  # load error 0.418, margin 60.2°
```

- `Ms` limits the peaks of S and T, which is another way to ask for a robust loop. It guarantees a phase margin: at least 49° for 1.2, 42° for 1.4, 36° for 1.6 and 29° for 2. The report gives the margin that came out.
- If you also want a certain margin, give `pm` too. With `Ms` it is a minimum: `pid_tune(GP, "PIDF", 50, pm=60, Ms=1.4)`.
- If you would rather think in margins only, use `pid_tune(GP, "PIDF", 50, pm=60, placement="least-error")`. The peaks are then at most 2.
- From `2 * wc` up, the loop gain is at least 3 dB down, so `wc` stays the real crossover.
- If the loop gain doesn't fall to zero at high frequency, it ends at `1 - 1/Ms` or less. Then a small extra delay can't break the limit. This matters mostly for a PID without a filter.
- A PI gains little from this, because the crossover and the margin leave it no free parameter.
- If no design meets the limits, the `ValueError` says why, and suggests an `Ms` or a `pm` if it found one that works.

### What robustness costs

`Ms` is the dial between robustness and load error: a higher limit allows less load error and a loop that is less robust. `trade_off()` designs at several limits, so that you can see the trade before you choose:

```python
found = pidtuner.trade_off(GP, "PIDF", 50, pm=60, T=0.005)
print(found)
```

```
Ms limit  load error     Ms     Mt   margin   crossover  kind
     1.4      0.4176   1.39   1.30    60.2°          50  PIDF
     1.6      0.3656   1.40   1.53    60.0°          50  PIDF
     1.8      0.3656   1.40   1.53    60.0°          50  PIDF
       2      0.3656   1.40   1.53    60.0°          50  PIDF
No design at Ms = 1.2: found no PIDF controller with its crossover at 50 rad/s that keeps the peaks of S and T at or below 1.2. [...]
```

- Each row is the design of `pid_tune` with that limit. The limits are 1.2, 1.4, 1.6, 1.8 and 2.0, or those you give as `Ms=(1.4, 1.5, 1.7)`.
- With this crossover and a margin of at least 60°, a limit of 1.6 in place of 1.4 lowers the load error by 12%. The peak of T rises from 1.30 to 1.53 and the peak of S hardly moves (1.39 to 1.40). A higher limit changes nothing more, because the design with the least load error has those peaks.
- Without `pm` the margin may fall, and the limit alone says how robust the loop is. Then `trade_off(GP, "PIDF", 50, T=0.005, Ms=(1.4, 1.5, 1.7, 2.0))` gives load errors of 0.418, 0.0616, 0.0337 and 0.0237, with margins of 60.2°, 48.3°, 39.3° and 33.0°.
- Without `wc`, each design also has its own crossover: `trade_off(GP, "PIDF", T=0.005)`.
- `found[1]` is the second design, with its `report()`. `found.Ms_limit`, `found.iae`, `found.Ms` and `found.Mt` are arrays, for a plot. `found.skipped` lists the limits that no design meets, with the reason.
- The time is that of one design for each limit.

### Without a crossover

What limits the gain of a loop is usually a delay, so the tuner must know about it. Here it is the delay of the sampling, which comes from `T`: the controller's output is held for a sample, and that delays it by half a sample on average.

```python
C = pidtuner.pid_tune(GP, "PIDF", T=0.005)   # a program that runs every 5 ms
print(C)
print(C.report())
```

This prints:

```text
PIDF: Kp = 0.753808, Ki = 8.00044, Kd = 0.104057, Tf = 0.00859887
Asked for a PIDF with peaks of S and T of at most 1.4, got a PIDF.
Load error (IAE) 0.2341, crossover 38.76 rad/s, phase margin 55.3°, Ms 1.40, Mt 1.40, stable
The loop goes unstable if its gain rises by a factor of 9.32 or falls by a factor of 4.16.
Fast noise: a sudden measurement error of 1 moves the output by 10.1 (Mn is 12.9)
Random noise: its rms in the output is 12 times that in the measurement, at T = 0.005 s
Method: least IAE with the Nyquist curve outside the Ms and Mt circles, filter pole at 3 wc
Sources: Garpinger & Hägglund (2008); Garpinger (2009), chapter 4
```

- A higher `Ms`, up to 2, gives a faster loop that is less robust.
- `C.iae` is the load error. Designs with a given crossover have it too, so you can compare the two.
- With `T`, the peaks of S and T are at most `Ms` for the real program too, with the controller converted by Tustin's method. With a given crossover, the tuner checks the program and tells you if it is less robust than the design.
- If your loop has another delay, put it in `L` with `control.pade`.
- `T` doesn't go with a `"PID"`. Without a filter it can't run as a program, so ask for a `"PIDF"`.
- If the plant doesn't limit the gain, or no design is robust enough, the `ValueError` says what to change.

### Less measurement noise (optional)

The controller also reacts to errors in the measurement, so its output is never quite still. You don't have to do anything about that, but you can if the output jumps too much:

1. Look at the line "Fast noise" in the report. The design above moves the output by 10.1 V for a sudden error of 1 rad. One count of the motor's encoder is 2π/2048 = 0.00307 rad, so it moves the output by 31 mV.
2. If that is too much, ask for a lower `Mn` than the report gives. Here it is half:

```python
C = pidtuner.pid_tune(GP, "PIDF", T=0.005, Mn=7)
print(C.report())
```

This prints:

```text
Asked for a PIDF with peaks of S and T of at most 1.4 and an Mn of at most 7, got a PIDF.
Load error (IAE) 0.3199, crossover 28.68 rad/s, phase margin 50.3°, Ms 1.40, Mt 1.40, stable
The loop goes unstable if its gain rises by a factor of 12.3 or falls by a factor of 5.9.
Fast noise: a sudden measurement error of 1 moves the output by 5.87 (Mn is 7)
Random noise: its rms in the output is 6.62 times that in the measurement, at T = 0.005 s
Method: least IAE with the Nyquist curve outside the Ms and Mt circles and Kp + Kd/Tf at most 7, filter found by the search
Sources: Garpinger & Hägglund (2008); Garpinger (2009), chapter 4; Šekara & Mataušek (2012), eq. 4; Garpinger (2015), eq. 3.12
```

One count now moves the output by 18 mV. The price is a higher load error, 0.320 instead of 0.234.

- If you already know how far the output may jump, divide that by the size of the error. For 50 mV per count, use `Mn=0.05 / (2 * np.pi / 2048)`. The program's jump is usually a little lower than that.
- With `Mn`, the search also finds the filter, so leave out `filter_ratio`. That can help even if the noise is fine: `Mn=C.Mn`, with the C of the first design, keeps the same number and lowers the load error from 0.234 to 0.152.
- `Mn` applies only without a crossover. `C.Mn` is the value of any design, also of one with a crossover.
- If a PIDF can't use the derivative part under your limit, you get a PI and a warning. If no design meets it, the `ValueError` gives an `Mn` that works, if there is one.
- [A primer on Mn](https://github.com/ricopicone/pidtuner/blob/main/docs/pid-tuning.md#a-primer-on-mn) explains the theory and what `Mn` doesn't cover. You don't need it to use `Mn`.

### Less random noise (optional)

`Mn` suits errors that come in steps, such as an encoder's counts. An analog sensor has random noise instead. For that, use the line "Random noise" in the same way: the first design's output has 12 times the noise of the measurement, so ask for less with `noise`.

```python
C = pidtuner.pid_tune(GP, "PIDF", T=0.005, noise=6)                        # load error 0.363
C = pidtuner.pid_tune(GP, "PIDF", T=0.005, noise=6, filter="measurement")  # load error 0.306
```

- `noise` needs `T`, because the noise in the output depends on how often the program samples.
- `filter="measurement"` gives another kind of PIDF, with a second-order filter on the whole measurement. It helps against random noise if the program samples fast, more than about 40 times the crossover frequency, or if the limit is strict. It doesn't help against jumps: for the same random noise, its jumps are usually larger.
- **That PIDF has another formula:** (Kp + Ki/s + Kd·s)/(Tf²s²/2 + Tf·s + 1). Don't put its gains into the formula of the other one. `print(C)` says which one it is, and `C.tf` is right for both. As a program it takes two biquads instead of one.
- `H2=...` instead of `noise` limits the H2 norm of C·S, the measure of noise in most papers. It needs no `T`, and only works with `filter="measurement"`. Use it to compare a design with published ones.
- [Part 4 of the method note](https://github.com/ricopicone/pidtuner/blob/main/docs/pid-tuning.md#part-4-a-limit-on-random-noise) explains the two measures and the filter.

### Tuning rules

`pidtuner.simc()` and `pidtuner.amigo()` tune by two published rules, Skogestad's SIMC and Åström and Hägglund's AMIGO. Each reduces the plant to the simple model its rule assumes, by the rule's own procedure, applies the formulas, and checks the result on the full plant. They return the same kind of result as `pid_tune`, so you can compare the designs:

```python
C = pidtuner.simc(GP, "PIDF", T=0.005)                 # tau_c = theta: fast, Ms 2.32, so it warns
C = pidtuner.simc(GP, "PIDF", tau_c=0.00625, T=0.005)  # twice theta: slower, Ms 1.76
C = pidtuner.amigo(GP, "PIDF", T=0.005)                # no knob: Ms 1.65
print(C.model)                                         # the model the rule used
```

- Give a delay of the plant as `delay=`, not with `control.pade`: the rules would count a Padé factor as a lag and a zero, and they warn if they see one.
- `C.Ms` is the peak of the sensitivity in the report. Part 5's table gives the program's own peaks, which are a little higher.
- Both refuse plants their rules don't cover, such as unstable ones. The error suggests `pid_tune`.
- [Part 5 of the method note](https://github.com/ricopicone/pidtuner/blob/main/docs/pid-tuning.md#part-5-simc-and-amigo) gives the formulas, the reductions and how the rules compare with `pid_tune`.

## Methods and sources

The design methods come from the literature: mainly Åström and Hägglund's 1984 paper on phase-margin tuning, Garpinger and Hägglund's 2008 paper on robust PID design, the 2007 paper of Karimi, Kunze and Longchamp on designs with a given crossover, the limits on measurement noise of Šekara and Mataušek (2012), Garpinger (2015) and Soltesz et al. (2017), and the tuning rules of Skogestad (2003) and Åström and Hägglund (2006). [How `pid_tune()` designs a controller](https://github.com/ricopicone/pidtuner/blob/main/docs/pid-tuning.md) gives each formula and its source, and compares the designs with published ones. One method is not from the literature: the placement rule and its two dials, below.

The numbers in brackets are those of the method note's list of references.

- **A crossover and a phase margin**, `pid_tune(L, kind, wc, pm)`. The gains come from equations. A PI is the one PI that meets both [3, eq. 8.12], or an integrator, its limit [3, after eq. 8.13]. A PID or PIDF has two equal zeros, Ti = 4 Td [1, eqs. 9–12; 2], or its integral zero at a fixed ratio below the crossover [1, p. 649].
- **A rule for the integral zero, and two dials**, `pid_tune(L, "PIDF", wc, placement="rule")`. The gains come from the same angle condition [1, eq. 9]. The integral zero is put by a rule, and the dials `position` and `Mt_aim`, from a study by the package's author that is not yet published. The method note gives the formulas, what they were tested on, and where `Mt_aim` failed its test.
- **The least load error at a crossover**, `pid_tune(L, kind, wc, Ms=1.4)`. A search over the integral and derivative gains. The problem is much like one of Karimi, Kunze and Longchamp [16, sec. 3.4], with the crossover fixed, the limits on the peaks of S and T as in [8], and the least load error as the aim.
- **What robustness costs**, `trade_off(L, kind, wc)`. The designs of `pid_tune` at several limits on the peaks. Garpinger, Hägglund and Åström [24] study this trade-off between load error and robustness for PI and PID controllers.
- **No crossover**, `pid_tune(L, kind)`. The least load error with the peaks of S and T at most `Ms`: the method of Garpinger and Hägglund [8], described in chapter 4 of [9].
- **A limit on fast measurement noise**, `Mn`. The limit is on Kp + Kd/Tf, which Šekara and Mataušek [12, eq. 4 and below] use to limit the noise. Garpinger [5, eq. 3.12] states the problem with the H2 norm and a second-order filter.
- **A limit on random noise**, `noise` or `H2`. `noise` is the rms of the noise in a program's output over that in the measurement: the square root of the ratio of the variances [5, eq. 3.7], for errors that are independent from sample to sample. `H2` is the H2 norm of C·S [5, eq. 3.8]. Garpinger [5, eq. 3.12 and paper IV, eq. 13] looks for the least load error under a limit on it, and Soltesz, Grimholt and Skogestad [13, sec. 4.2] do too.
- **The filter on the measurement**, `filter="measurement"`. The second-order filter of [5, paper IV, eq. 4] and [14, eq. 3].
- **SIMC**, `simc(P, kind)`. Skogestad's half rule and settings [18, eqs. 10–12, 23–27 and 35–38], with rules T1 to T3 as corrected in [19, eq. 5.15], and the improved rules of Grimholt and Skogestad [20] as an option.
- **AMIGO**, `amigo(P, kind)`. Åström and Hägglund's rules [21, ch. 7], first published in [22] for a PI and in [23] for a PID.

- [1] Åström, K. J. & Hägglund, T. (1984). Automatic tuning of simple regulators with specifications on phase and amplitude margins. *Automatica* 20(5), 645–651. [doi:10.1016/0005-1098(84)90014-1](https://doi.org/10.1016/0005-1098(84)90014-1), [open copy](https://lup.lub.lu.se/record/8496536)
- [2] Ziegler, J. G. & Nichols, N. B. (1942). Optimum settings for automatic controllers. *Transactions of the ASME* 64(8), 759–765. [doi:10.1115/1.4019264](https://doi.org/10.1115/1.4019264)
- [3] Åström, K. J. & Murray, R. M. (2004). PID control. [Chapter 8 of a draft of *Feedback Systems*](https://www.cds.caltech.edu/~murray/courses/cds101/fa04/caltech/am04_ch8-3nov04.pdf), 3 November 2004.
- [5] Garpinger, O. (2015). [*Analysis and Design of Software-Based Optimal PID Controllers*](https://lucris.lub.lu.se/ws/files/3650342/5275184.pdf). Doctoral thesis, Lund University.
- [8] Garpinger, O. & Hägglund, T. (2008). A software tool for robust PID design. *IFAC Proceedings Volumes* 41(2), 6416–6421. [doi:10.3182/20080706-5-KR-1001.01082](https://doi.org/10.3182/20080706-5-KR-1001.01082)
- [9] Garpinger, O. (2009). [*Design of Robust PID Controllers with Constrained Control Signal Activity*](https://lup.lub.lu.se/search/files/3401075/8146224.pdf). Licentiate thesis, Lund University.
- [12] Šekara, T. B. & Mataušek, M. R. (2012). [PID controller tuning based on the classification of stable, integrating and unstable processes in a parameter plane](https://cdn.intechopen.com/pdfs/37947/InTech-Pid_controller_tuning_based_on_the_classification_of_stable_integrating_and_unstable_processes_in_a_parameter_plane.pdf). Chapter 6 of *Frontiers in Advanced Control Systems*, InTech.
- [13] Soltesz, K., Grimholt, C. & Skogestad, S. (2017). [Simultaneous design of proportional–integral–derivative controller and measurement filter by optimisation](https://lup.lub.lu.se/search/files/16435311/soltesz16.pdf). *IET Control Theory & Applications* 11(3), 341–348. [doi:10.1049/iet-cta.2016.0297](https://doi.org/10.1049/iet-cta.2016.0297)
- [14] Romero Segovia, V., Hägglund, T. & Åström, K. J. (2014). [Design of measurement noise filters for PID control](https://skoge.folk.ntnu.no/prost/proceedings/ifac2014/media/files/1486.pdf). *IFAC Proceedings Volumes* 47(3), 8359–8364. [doi:10.3182/20140824-6-ZA-1003.01486](https://doi.org/10.3182/20140824-6-ZA-1003.01486)
- [16] Karimi, A., Kunze, M. & Longchamp, R. (2007). Robust controller design by linear programming with application to a double-axis positioning system. *Control Engineering Practice* 15(2), 197–208. [doi:10.1016/j.conengprac.2006.06.002](https://doi.org/10.1016/j.conengprac.2006.06.002)
- [18] Skogestad, S. (2003). Simple analytic rules for model reduction and PID controller tuning. *Journal of Process Control* 13(4), 291–309. [doi:10.1016/S0959-1524(02)00062-8](https://doi.org/10.1016/S0959-1524(02)00062-8)
- [19] Skogestad, S. & Grimholt, C. (2012). The SIMC method for smooth PID controller tuning. Chapter 5 of *PID Control in the Third Millennium*, Springer, 147–175. [doi:10.1007/978-1-4471-2425-2_5](https://doi.org/10.1007/978-1-4471-2425-2_5)
- [20] Grimholt, C. & Skogestad, S. (2018). Optimal PI and PID control of first-order plus delay processes and evaluation of the original and improved SIMC rules. *Journal of Process Control* 70, 36–46. [doi:10.1016/j.jprocont.2018.06.011](https://doi.org/10.1016/j.jprocont.2018.06.011)
- [21] Åström, K. J. & Hägglund, T. (2006). *Advanced PID Control*. ISA, Research Triangle Park, NC.
- [22] Hägglund, T. & Åström, K. J. (2002). Revisiting the Ziegler–Nichols tuning rules for PI control. *Asian Journal of Control* 4(4), 364–380. [doi:10.1111/j.1934-6093.2002.tb00076.x](https://doi.org/10.1111/j.1934-6093.2002.tb00076.x)
- [23] Åström, K. J. & Hägglund, T. (2004). Revisiting the Ziegler–Nichols step response method for PID control. *Journal of Process Control* 14(6), 635–650. [doi:10.1016/j.jprocont.2004.01.002](https://doi.org/10.1016/j.jprocont.2004.01.002)
- [24] Garpinger, O., Hägglund, T. & Åström, K. J. (2014). Performance and robustness trade-offs in PID control. *Journal of Process Control* 24(5), 568–577. [doi:10.1016/j.jprocont.2014.02.020](https://doi.org/10.1016/j.jprocont.2014.02.020)

## Tests

In the root of the repository, run

```
uv run --with pytest pytest -q
```

or, with pip, `pip install -e . pytest` and then `pytest -q`. There are 908 tests. Many of them run a search, and together they need about 40 minutes of processor time on an M-series Mac.

## Validation

The scripts in [`validation/`](https://github.com/ricopicone/pidtuner/blob/main/validation/README.md) compare the designs with published optimal designs and with separate searches. They take too long for the tests, and one needs a report that may not be redistributed. `validation/README.md` says how to run each one, for example

```
uv run python validation/rules.py
```

`tools/compare_with_rtcbook.py` checks that the package designs the same controllers as rtcbook 0.8.1 (see History):

```
uv run --no-project --python 3.12 --with-editable . --with rtcbook==0.8.1 python tools/compare_with_rtcbook.py
```

## History

`pidtuner` 0.1.0 is the tuner of the [`rtcbook`](https://pypi.org/project/rtcbook/) package, the Python helpers for *An Introduction to Real-Time Computing for Mechanical Engineers* ([rtcbook.org](https://rtcbook.org)). It was split from rtcbook 0.8.1 on 2026-12-23: from the repository [rtc-book/source](https://github.com/rtc-book/source), commit [882b8e8](https://github.com/rtc-book/source/commit/882b8e83b48f49eb36cc9f030d03b9034b21776b), folder `python/rtcbook`. The earlier history of the code is there.

- `rtcbook.pidtune()` is `pidtuner.pid_tune()` here, and the modules of `rtcbook.tuning` are those of `pidtuner`: `rtcbook.tuning.optimal` is `pidtuner.optimal`, for example. Nothing else changed.
- rtcbook 0.8.1 on PyPI has the same files as that commit. The commit named "rtcbook 0.8.1", aa8a3bb, is two commits earlier.
- The motor in the examples is that of the book's section 8.5. Its numbers are those of `rtcbook.parameters("T1a", examples=True)`.

[CHANGELOG.md](https://github.com/ricopicone/pidtuner/blob/main/CHANGELOG.md) lists the changes since.

## License

MIT.
