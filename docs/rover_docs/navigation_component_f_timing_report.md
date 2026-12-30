# Navigation F · Gateway tick alignment

December 30, 2026. The [disconnected chain](navigation_component_f_chain_report.md)
remains partial. This offline experiment isolates the effect of gateway
tick timing on progress. It uses the existing [C++ motion limiter](../../Rover/src/rover_control/cpp/motion.hpp)
with the shared [gateway profile](../../Rover/config/rover_control/cnc.yaml).
The selector, gateway, launchers, watchdogs and acceptance criteria remain
unchanged. The container was returned to stopped.

## Method

The [replay driver](../../Rover/tests/navigation/f/replay_gateway.py) takes
the first three seconds of every detour pivot or translation that lasted
at least three seconds in the saved chain recordings. This yielded ten
pivots and one translation. Two interrupted translations ended before the
window closed. The driver skips pytest aliases, checks the zero initial
state and preserves all selected commands, including all 296 zeros.
There were 296 raw map updates in these windows.

The [C++ replay](../../Rover/tests/navigation/f/replay_gateway.cpp) uses
the original command order and steady subscriber receipt times as a proxy
for gateway input. At each tick, it processes requests up to and including
the tick before invoking the limiter. It integrates the signed output
over the three-second wall interval, holding each output until the next
tick. It compares the magnitude with the 5° pivot or 50 mm translation
progress requirement. This measures commanded displacement. The actual
executive checks synthetic feedback in simulated time.

Each window has three schedules.

- Observed uses the original downstream receipt times as tick estimates.
- Fixed uses 20 Hz ticks with the first tick shifted from 0 to 49.9 ms
  after the action starts, in 0.1 ms steps.
- Variable sweeps the same 500 offsets and preserves the recorded spacing
  between downstream receipts. If the recorded intervals end early, the
  replay uses the nominal period for the final tick.

## Measurements

| Failed chain window | Recorded synthetic progress | Fixed replay range | Fixed offsets passing | Variable offsets passing |
| --- | ---: | ---: | ---: | ---: |
| Trial 10 continuation, first pivot | 1.59° | 1.50–47.60° | 309/500 | 245/500 |
| Trial 6 continuation, first translation | 10.56 mm | 9.00–277.31 mm | 214/500 | 231/500 |

For the trial 10 pivot, the 2.6 ms offset sampled zero on 46 of 60
ticks and peaked at 0.0375 rad/s. At 10.9 ms, 21 ticks sampled zero
and the output reached 0.5 rad/s. For the trial 6 translation, the
4.1 ms offset sampled zero on 48 ticks and peaked at 0.015 m/s.
At 12.5 ms, 23 ticks sampled zero and the output reached 0.15 m/s.
The command streams were identical within each comparison. A zero
target makes the limiter decelerate, so the sequence of sampled
targets determines how much speed the gateway can accumulate.

Applying the same offset relative to each action start, 148 of 500
fixed offsets met the progress minimum in all eleven windows. The
range was 9.8–24.5 ms. With recorded spacing, 132 offsets met all
eleven minima, spanning 10.5–23.6 ms. These counts describe the
sampled offsets. They are not success probabilities. Each window
starts from rest and the commands remain fixed even when the
replayed output would have changed future pose and controller inputs.

Across 648 measured output intervals, the median was 51.24 ms and
the range was 39.94–60.12 ms. The 95th percentile absolute departure
from 50 ms was 8.02 ms. The observed-timing replay reproduced the
pass or fail classification of all eleven recorded output integrals.
The largest pivot discrepancy was 18.88° in trial 6's blocked case.
The two subscriber streams have independent delivery delays. They
cannot establish exact callback ordering inside the gateway.

## Review decision

The timing experiment demonstrates sensitivity to the placement of
gateway ticks within the command stream. The passing offsets are
relative to individual action starts. A continuously running gateway
has its own clock, and successive actions start at different phases.
A fixed startup delay would need separate validation. The full
detour remains unqualified. D remains partial.

The next proposed gate is a disconnected trace of gateway receipt
and timer dispatch on its own steady clock, paired with selector
withdrawal and fresh grant times. This would test whether the timing
effect persists at the actual callback boundary before reviewing any
change to command handling.

## Reproduction

Run from the Jazzy container's Rover directory. The script requires
the C++ compiler and Python YAML package. It does not start ROS.

```bash
python3 -B tests/navigation/f/replay_gateway.py \
  artifacts/navigation/f-chain-5Ilriu8e artifacts/navigation/f-phase-new
```

The verified results are in `Rover/artifacts/navigation/f-phase-20261230-r4/`.
The two final sweeps produced byte-identical phase tables. The files
`phases.csv`, `summary.json` and `common_offsets_ns.json` contain the
11,011 replay rows, per-window summaries and shared offsets. The
original chain recordings and the earlier diagnostic outputs are retained.
