# Acoustic Bat-Drone

An attempt at ultrasonic echolocation for a small drone that has to move
through smoke, dust or darkness where a camera is useless.

What exists today is the signal processing, tested on synthetic echoes. That is
all.

## What this is, and what it is not

It is a causal DSP chain that turns one received ping into a distance, a
synthetic scene with a wall, a propeller and a stated noise level, and a
self-test that sweeps true distance and prints what it actually measured.

It is not:
# Acoustic Bat-Drone

An attempt at ultrasonic echolocation for a small drone that has to move
through smoke, dust or darkness where a camera is useless.

What exists today is the signal processing, tested on synthetic echoes. That is
all.

## What this is, and what it is not

It is a causal DSP chain that turns one received ping into a distance, a
synthetic scene with a wall, a propeller and a stated noise level, and a
self-test that sweeps true distance and prints what it actually measured.

It is not:

- Hardware. No microphone or transducer has been connected to anything.
- Flight. Nothing here has flown, and there is no flight code.
- Firmware. No microcontroller build, no real-time loop, no C++.
- AI. No model, no training, no inference. The detector is a matched filter, a
  median and a threshold.

Everything below is measured inside a simulation. Treat it as evidence that the
signal processing is correct, not as evidence that the drone works.

## Running it

    python3 -m pip install -r requirements.txt
    python3 simulation.py

That runs the full sweep and takes about 15 seconds on one core. Options:

    python3 simulation.py --budget-only        # just the link budget
    python3 simulation.py --seeds 40 --pings 128
    python3 simulation.py --rpm 24000
    python3 simulation.py --json results/sweep.json   # the artifact the tests read

## Tests, CI and the committed sweep

    python3 -m unittest discover -s tests -v

No extra dependency: the tests use `unittest` from the standard library, plus
numpy and scipy from `requirements.txt`. They assert the four fixes below
instead of trusting the prose: the filter is causal, the template goes through
the same receive chain, the peak lands on the right sample, and `detect()`
returns `None` rather than a range on noise, which `navigation_decision()`
turns into `HOLD_NO_RETURN` instead of `MOVE_FORWARD`.

`results/sweep.json` is the measured sweep as a file rather than a table in this
README, written by `python3 simulation.py --json results/sweep.json`.
`tests/test_claims.py` checks the claims below against it. Regenerate it in the
same commit as any change that moves the numbers, and re-run the tests with
`SWEEP_REPRODUCE=1` to confirm the committed file still matches a fresh sweep.

CI runs the tests on every push and pull request, and one full `simulation.py`
run, so a broken simulation fails the build instead of sitting there.

## The DSP

`dsp.py`, in order:

1. **Causal bandpass.** 4th-order Butterworth, 36-44 kHz, as second-order
   sections, run once forward with `sosfilt`. The previous version used
   `filtfilt`, which runs the filter backwards as well, needs the whole
   recording before it can emit a sample, and therefore cannot run on a drone
   that is still listening.
2. **Matched filter.** The template is the transmitted chirp taken through the
   *identical* receive chain, so the echo and the template have been shaped the
   same way. Correlating a bandpassed echo against a raw chirp is a mismatch and
   both lowers the peak and moves it.
3. **Square-law integration over 64 pings.** Power, not amplitude: at these
   signal-to-noise ratios an envelope detector is badly inefficient, because the
   echo barely lifts the mean of a Rayleigh envelope above the noise mean.
4. **Robust noise level** from the median of the power envelope inside the range
   gate. The median is used so the echo does not have to be masked out of its
   own noise estimate.
5. **Threshold as a peak-to-noise ratio**: peak power in the gate over that
   median. A noise-only gate measures 1.41 at 64 pings (measured, 60 runs, max
   1.58), so the threshold of 1.75 sits above the noise floor rather than inside
   it.
6. **Sub-sample peak** by a parabola through the three samples around the
   maximum. One sample of round-trip delay is 1.7 mm of range at 100 kHz (3.4 mm
   of path).

`scene.py` builds the synthetic echo and noise, `simulation.py` runs the sweep,
`obstacle_avoidance.py` turns a detection into a flight command.

One step of that chain is not sample-by-sample causal. `signal.hilbert` is an
FFT over the whole correlation record, so the envelope at one lag depends on
lags after it. That is fine offline, where the record already exists, but it is
not something a live loop can do: the port becomes a fixed-lag FIR Hilbert
filter, and the lag it adds has to be subtracted from the peak position. The
bandpass and the correlation themselves only ever use samples that have already
arrived, and `tests/test_dsp.py` checks both halves of that statement rather
than asserting the whole chain is causal.

### The failure that was fixed

The previous version reported a clear path at a wall. Four things caused it:

- `filtfilt` made the filter non-causal, so it could not have run live anyway.
- The template was the unfiltered chirp, so the correlation peak landed at
  sample 602 instead of 699 for a 1.2 m wall.
- The threshold was 5x the median envelope, but the noise peak in a gate of
  this length only reaches about 3x the median. Nothing could ever cross it.
- `argmax` over the whole record is not a detector. When the echo is below the
  noise, `argmax` returns a noise peak, and the code read that as a range.

All four are gone. `detect()` now returns `None` when nothing clears the
threshold, and `navigation_decision()` answers `HOLD_NO_RETURN` for `None`
rather than `MOVE_FORWARD`. A missing echo means the range is unknown; it is
not a clear path.

## The noise model and the budget

These numbers are assumed, not measured from hardware:

- **Echo amplitude** `0.15 / (1 + 2d)`: 0.094 at 0.3 m, 0.050 at 1 m, 0.021 at
  3 m. Deliberately weak; a real wall returns more than this.
- **Broadband noise**: white Gaussian, sigma 0.5 across the whole 0-50 kHz band.
  Inside the 8 kHz passband that is sigma 0.20. This number was inherited from
  the previous version of this file; it is not measured. See "Is the noise
  model right?" below.
- **Propeller**: blade-pass tone plus harmonics falling as 1/k^1.5, plus the
  broadband term above. RPM is adjustable.

The in-band signal-to-noise ratio is `(a^2 / 2) / sigma_in^2`, which gives
-9.6 dB at 0.3 m and -15.1 dB at 1 m. A 1.5 ms chirp across 8 kHz has a
time-bandwidth product of 12, so the matched filter recovers 2BT = 24, or
13.8 dB. Net matched-filter output is +4.2 dB at 0.3 m and -1.2 dB at 1 m. That
is the whole story: everything below is that budget playing out.

Note that the bandpass does not improve this figure against white noise. A
matched filter already rejects out-of-band noise, so filtering first changes
nothing about the output SNR. What the bandpass buys is rejection of the
propeller tones and protection of the ADC's dynamic range.

The chirp is 1.5 ms because a pulsed sounder cannot listen while it transmits,
so anything closer than c*T/2 is blind. At 1.5 ms that is 0.26 m. It sweeps
36-44 kHz rather than the 38-42 kHz of the previous version: the wider sweep is
where most of the 13.8 dB of processing gain comes from.

### Why no notch filter

At 12,000 RPM with two blades the blade-pass frequency is 400 Hz. The harmonics
that reach the 36-44 kHz band are around the 100th, and at 1/k^1.5 the largest
is 0.0018 against an in-band noise sigma of 0.20: about 41 dB down. The bandpass
removes the low harmonics and the high ones never get near the floor, so no
notches are needed. `scene.worst_inband_harmonic()` prints this for any RPM
instead of assuming it.

That claim rests entirely on the 1/k^1.5 rolloff. With a shallower rolloff the
harmonic stack would reach the passband and the design would need notches.

### Is the noise model right?

Only partly, and this is the weakest part of the whole thing. Three published
measurements bracket it:

- On a CrazyFlie-class airframe with a MEMS microphone on the frame, the noise
  is "spread up to 25 kHz with strong tonal noise visible up to 6 kHz" ([HUM,
  SenSys 2024](https://doi.org/10.1145/3666025.3699337)). Very little is left
  above 25 kHz, so a flat sigma 0.5 floor is pessimistic for a small airframe.
- On a 1.3 kg Phantom-class airframe the motors alone produced "relatively
  intense pulsatile noise centered around 40.5 kHz" ([Scientific Reports
  2021](https://www.nature.com/articles/s41598-021-90905-0)). Bolting a 40 kHz
  detector to it cut the detection range for a 40 dB SPL source from 28 m to
  15 m.
- On small quadcopter motors, "adding a propeller introduces shaft order/blade
  passing frequency tones, and higher harmonics that are evident up to about
  4000 Hz", and "strong motor tones can be amplified by the propeller loading by
  5 to 15 dB" ([Huff & Henderson, NASA, AIAA/CEAS Aeroacoustics
  2018](https://ntrs.nasa.gov/api/citations/20180005543/downloads/20180005543.pdf)).
  That work stops well below our carrier, so it bounds where the tonal content
  lives but says nothing about the level at 40 kHz.

Those point in opposite directions. As a flat broadband floor, sigma 0.5 is
probably harsher than a real small airframe. But the more serious problem is the
shape, not the level: on some airframes the dominant noise at 40 kHz is a
narrow, pulsatile line from the motors, and this model has no such line. A flat
floor and a line at the carrier are not the same problem, and the DSP that
handles one does not automatically handle the other.

So the 0.6 m above is the range at an assumed noise level, not the range of the
project. If the real airframe turns out to have a motor line near 40 kHz, the
fix is a notch or a carrier offset, not more transmit power. That also qualifies
the notch-free claim just above: it holds for the propeller harmonics, and it
says nothing about motor commutation noise.

### What to measure before buying anything

One experiment decides whether this design is worth building, and it needs no
drone:

1. Motors spinning, propellers off, spectrum read at 36-44 kHz. This isolates
   commutation noise. It gives a floor, not the answer, because the 2018
   measurements show prop loading raises motor tones by 5 to 15 dB.
2. The same again with propellers fitted, at hover RPM. That second number is
   the one the whole design turns on.

If it comes back as a flat floor, the range is probably in the 1.5 to 3 m band
and this DSP works. If there is a tonal line sitting on the carrier, more
transmit power will not fix it and the design needs a notch or a carrier offset.
Until that measurement exists, every range figure in this repository is
conditional on an assumption, and the assumption is stated above rather than
hidden.

## Measured results

True output of `python3 simulation.py`, 20 seeds per distance, 64 pings per
measurement. Distances are metres, errors are centimetres. The same numbers are
committed as [`results/sweep.json`](results/sweep.json), and the tables below are
a copy of it.

Link budget at the assumed noise (sigma 0.5):

```
   dist m   echo amp   in-band SNR   after MF    measured PNR
     0.30     0.0937       -9.6 dB       4.2 dB         2.36
     0.50     0.0750      -11.5 dB       2.3 dB         1.89
     0.75     0.0600      -13.5 dB       0.3 dB         1.68
     1.00     0.0500      -15.1 dB      -1.2 dB         1.36
     1.25     0.0429      -16.4 dB      -2.6 dB         1.30
     1.50     0.0375      -17.6 dB      -3.7 dB         1.11
     1.75     0.0333      -18.6 dB      -4.8 dB         1.21
     2.00     0.0300      -19.5 dB      -5.7 dB         1.05
     2.25     0.0273      -20.3 dB      -6.5 dB         1.23
     2.50     0.0250      -21.1 dB      -7.3 dB         1.08
     2.75     0.0231      -21.8 dB      -8.0 dB         1.15
     3.00     0.0214      -22.4 dB      -8.6 dB         1.16
```

Sweep at the assumed noise, sigma 0.5:

```
   true m   median m   med err cm   max err cm   detected
     0.30       0.30          0.1          0.2      100%
     0.50       0.50          0.2          0.4       60%
     0.75       0.75          0.2          0.2       20%
     1.00         --           --           --        0%
     1.25         --           --           --        0%
     1.50         --           --           --        0%
     1.75         --           --           --        0%
     2.00         --           --           --        0%
     2.25         --           --           --        0%
     2.50         --           --           --        0%
     2.75         --           --           --        0%
     3.00         --           --           --        0%
```

Sweep at half the noise, sigma 0.25 (6 dB better):

```
   true m   median m   med err cm   max err cm   detected
     0.30       0.30          0.0          0.1      100%
     0.50       0.50          0.1          0.2      100%
     0.75       0.75          0.1          0.2      100%
     1.00       1.00          0.1          0.3      100%
     1.25       1.25          0.1          0.3       95%
     1.50       1.50          0.1          0.4       60%
     1.75       1.75          0.2          0.3       30%
     2.00       2.00          0.2          0.7       25%
     2.25       2.25          0.0          0.0        5%
     2.50       2.51          0.7          0.7        5%
     2.75       2.75          0.4          0.4        5%
     3.00         --           --           --        0%
```

Sweep at a quarter of the noise, sigma 0.125 (12 dB better):

```
   true m   median m   med err cm   max err cm   detected
     0.30       0.30          0.0          0.1      100%
     0.50       0.50          0.0          0.1      100%
     0.75       0.75          0.0          0.1      100%
     1.00       1.00          0.0          0.1      100%
     1.25       1.25          0.1          0.3      100%
     1.50       1.50          0.0          0.3      100%
     1.75       1.75          0.1          0.2      100%
     2.00       2.00          0.1          0.4      100%
     2.25       2.25          0.1          0.3      100%
     2.50       2.50          0.1          0.3      100%
     2.75       2.75          0.1          0.4       95%
     3.00       3.00          0.1          0.2       95%
```

And the case that started this, a wall at 1.2 m:

```
   sigma    detected   measured m   command
   0.500      0/10         --   ACTION: HOLD_NO_RETURN
   0.250     10/10          1.20   ACTION: MOVE_FORWARD
   0.125     10/10          1.20   ACTION: MOVE_FORWARD
```

## What this proves

The DSP is correct. Where the link budget allows a detection, the measured
distance is within a centimetre of the truth, the peak sits on the right sample,
and the detector stays quiet when there is nothing there.

## What this does not prove

At the noise level assumed here the system reaches about 0.6 m, not 3 m. No
amount of DSP recovers that: matched filtering is already optimal for this
signal and noise, and the tables show the wall is the link budget, not the
code.

The measured scaling is the physics. Echo power falls as 1/d^2, so each 6 dB of
signal-to-noise buys double the range, and the tables show exactly that. A
quarter of the noise, 12 dB, carries the same sweep all the way to 3 m. There
are only three places to find those 12 dB:

- A louder transmitter, or a better reflector. The 0.15/(1+2d) echo model is
  deliberately pessimistic; a real wall at 1 m returns considerably more.
- A longer chirp. 4 ms would give 2BT = 64 instead of 24, worth 4.3 dB, but it
  pushes the blind zone out to 0.69 m, which breaks close-in avoidance.
- More pings. 4x the pings is 6 dB, so 256 instead of 64. At a 50 Hz ping rate
  that is 5 seconds per measurement, too slow to fly on.

The DSP is therefore not "complete" for the stated 3 m goal. It is correct and
it is honest about where it stops.

Nothing here has been validated against a real transducer, a real propeller or a
real wall. The noise model is an assumption. If the real propeller is quieter at
40 kHz than sigma 0.5 implies, the range improves; if it is louder, the range
shrinks. That is the next thing to measure, and it needs hardware.

## Assumptions in the simulation

- Single point reflector, stationary, broadside. No multipath, no surface
  absorption, no target directivity, no Doppler, no direct-path coupling between
  transmitter and receiver.
- Speed of sound fixed at 343 m/s, no temperature or humidity dependence.
- Propeller harmonics fall as 1/k^1.5 and are stationary over a burst.
- The echo is the transmitted chirp, scaled and delayed. No target resonance.
- The blind zone is exactly c*T/2: the receive gate opens when the transmit
  window closes.

## Hardware (not built)

None of this is wired up. It is the plan, not a record.

| Part | Purpose |
| --- | --- |
| 40 kHz transducers | transmit and receive |
| low-noise preamp | bring the echo up to the ADC |
| ESP32-S3 or Teensy 4.0 | 100 kHz+ sampling, runs the DSP |
| Crazyflie 2.1 | airframe |

## Budget

The DSP pipeline and the simulation are done, in this repository, for nothing.
The remaining lines are hardware only:

- $250 - Crazyflie 2.1 development drone.
- $200 - 40 kHz transducers and low-noise preamps.
- $150 - edge board with a 100 kHz+ ADC.
- $300 - hardware integration, 3D-printed acoustic shielding, smoke-chamber
  testing.

Total: $900. The firmware port is not priced here because it has not been
started and its size is not yet known.

## Roadmap

- [x] Causal DSP pipeline (`dsp.py`), self-tested
- [x] Synthetic scene and measured accuracy sweep (`scene.py`, `simulation.py`)
- [x] Tests and CI that check the claims in this README (`tests/`)
- [ ] Measure the real motor and propeller noise floor at 36-44 kHz, props-off
      then props-on. This decides the range.
- [ ] Order hardware
- [ ] Port the DSP to C++ for the ESP32/Teensy, including the fixed-lag
      Hilbert envelope
- [ ] Flight tests in a smoke-filled room

---

*Build log on X: [@Algo_Architect2](https://x.com)*

- Hardware. No microphone or transducer has been connected to anything.
- Flight. Nothing here has flown, and there is no flight code.
- Firmware. No microcontroller build, no real-time loop, no C++.
- AI. No model, no training, no inference. The detector is a matched filter, a
  median and a threshold.

Everything below is measured inside a simulation. Treat it as evidence that the
signal processing is correct, not as evidence that the drone works.

## Running it

    python3 -m pip install -r requirements.txt
    python3 simulation.py

That runs the full sweep and takes about 15 seconds on one core. Options:

    python3 simulation.py --budget-only        # just the link budget
    python3 simulation.py --seeds 40 --pings 128
    python3 simulation.py --rpm 24000

## The DSP

`dsp.py`, in order:

1. **Causal bandpass.** 4th-order Butterworth, 36-44 kHz, as second-order
   sections, run once forward with `sosfilt`. The previous version used
   `filtfilt`, which runs the filter backwards as well, needs the whole
   recording before it can emit a sample, and therefore cannot run on a drone
   that is still listening.
2. **Matched filter.** The template is the transmitted chirp taken through the
   *identical* receive chain, so the echo and the template have been shaped the
   same way. Correlating a bandpassed echo against a raw chirp is a mismatch and
   both lowers the peak and moves it.
3. **Square-law integration over 64 pings.** Power, not amplitude: at these
   signal-to-noise ratios an envelope detector is badly inefficient, because the
   echo barely lifts the mean of a Rayleigh envelope above the noise mean.
4. **Robust noise level** from the median of the power envelope inside the range
   gate. The median is used so the echo does not have to be masked out of its
   own noise estimate.
5. **Threshold as a peak-to-noise ratio**: peak power in the gate over that
   median. A noise-only gate measures 1.41 at 64 pings (measured, 60 runs, max
   1.58), so the threshold of 1.75 sits above the noise floor rather than inside
   it.
6. **Sub-sample peak** by a parabola through the three samples around the
   maximum. One sample is 3.4 mm of range at 100 kHz.

`scene.py` builds the synthetic echo and noise, `simulation.py` runs the sweep,
`obstacle_avoidance.py` turns a detection into a flight command.

### The failure that was fixed

The previous version reported a clear path at a wall. Four things caused it:

- `filtfilt` made the filter non-causal, so it could not have run live anyway.
- The template was the unfiltered chirp, so the correlation peak landed at
  sample 602 instead of 699 for a 1.2 m wall.
- The threshold was 5x the median envelope, but the noise peak in a gate of
  this length only reaches about 3x the median. Nothing could ever cross it.
- `argmax` over the whole record is not a detector. When the echo is below the
  noise, `argmax` returns a noise peak, and the code read that as a range.

All four are gone. `detect()` now returns `None` when nothing clears the
threshold, and `navigation_decision()` answers `HOLD_NO_RETURN` for `None`
rather than `MOVE_FORWARD`. A missing echo means the range is unknown; it is
not a clear path.

## The noise model and the budget

These numbers are assumed, not measured from hardware:

- **Echo amplitude** `0.15 / (1 + 2d)`: 0.094 at 0.3 m, 0.050 at 1 m, 0.021 at
  3 m. Deliberately weak; a real wall returns more than this.
- **Broadband noise**: white Gaussian, sigma 0.5 across the whole 0-50 kHz band.
  Inside the 8 kHz passband that is sigma 0.20. This number was inherited from
  the previous version of this file; it is not measured. See "Is the noise
  model right?" below.
- **Propeller**: blade-pass tone plus harmonics falling as 1/k^1.5, plus the
  broadband term above. RPM is adjustable.

The in-band signal-to-noise ratio is `(a^2 / 2) / sigma_in^2`, which gives
-9.6 dB at 0.3 m and -15.1 dB at 1 m. A 1.5 ms chirp across 8 kHz has a
time-bandwidth product of 12, so the matched filter recovers 2BT = 24, or
13.8 dB. Net matched-filter output is +4.2 dB at 0.3 m and -1.2 dB at 1 m. That
is the whole story: everything below is that budget playing out.

Note that the bandpass does not improve this figure against white noise. A
matched filter already rejects out-of-band noise, so filtering first changes
nothing about the output SNR. What the bandpass buys is rejection of the
propeller tones and protection of the ADC's dynamic range.

The chirp is 1.5 ms because a pulsed sounder cannot listen while it transmits,
so anything closer than c*T/2 is blind. At 1.5 ms that is 0.26 m. It sweeps
36-44 kHz rather than the 38-42 kHz of the previous version: the wider sweep is
where most of the 13.8 dB of processing gain comes from.

### Why no notch filter

At 12,000 RPM with two blades the blade-pass frequency is 400 Hz. The harmonics
that reach the 36-44 kHz band are around the 100th, and at 1/k^1.5 the largest
is 0.0018 against an in-band noise sigma of 0.20: about 41 dB down. The bandpass
removes the low harmonics and the high ones never get near the floor, so no
notches are needed. `scene.worst_inband_harmonic()` prints this for any RPM
instead of assuming it.

That claim rests entirely on the 1/k^1.5 rolloff. With a shallower rolloff the
harmonic stack would reach the passband and the design would need notches.

### Is the noise model right?

Only partly, and this is the weakest part of the whole thing. Three published
measurements bracket it:

- On a CrazyFlie-class airframe with a MEMS microphone on the frame, the noise
  is "spread up to 25 kHz with strong tonal noise visible up to 6 kHz" ([HUM,
  SenSys 2024](https://doi.org/10.1145/3666025.3699337)). Very little is left
  above 25 kHz, so a flat sigma 0.5 floor is pessimistic for a small airframe.
- On a 1.3 kg Phantom-class airframe the motors alone produced "relatively
  intense pulsatile noise centered around 40.5 kHz" ([Scientific Reports
  2021](https://www.nature.com/articles/s41598-021-90905-0)). Bolting a 40 kHz
  detector to it cut the detection range for a 40 dB SPL source from 28 m to
  15 m.
- On small quadcopter motors, "adding a propeller introduces shaft order/blade
  passing frequency tones, and higher harmonics that are evident up to about
  4000 Hz", and "strong motor tones can be amplified by the propeller loading by
  5 to 15 dB" ([Huff & Henderson, NASA, AIAA/CEAS Aeroacoustics
  2018](https://ntrs.nasa.gov/api/citations/20180005543/downloads/20180005543.pdf)).
  That work stops well below our carrier, so it bounds where the tonal content
  lives but says nothing about the level at 40 kHz.

Those point in opposite directions. As a flat broadband floor, sigma 0.5 is
probably harsher than a real small airframe. But the more serious problem is the
shape, not the level: on some airframes the dominant noise at 40 kHz is a
narrow, pulsatile line from the motors, and this model has no such line. A flat
floor and a line at the carrier are not the same problem, and the DSP that
handles one does not automatically handle the other.

So the 0.6 m above is the range at an assumed noise level, not the range of the
project. If the real airframe turns out to have a motor line near 40 kHz, the
fix is a notch or a carrier offset, not more transmit power. That also qualifies
the notch-free claim just above: it holds for the propeller harmonics, and it
says nothing about motor commutation noise.

### What to measure before buying anything

One experiment decides whether this design is worth building, and it needs no
drone:

1. Motors spinning, propellers off, spectrum read at 36-44 kHz. This isolates
   commutation noise. It gives a floor, not the answer, because the 2018
   measurements show prop loading raises motor tones by 5 to 15 dB.
2. The same again with propellers fitted, at hover RPM. That second number is
   the one the whole design turns on.

If it comes back as a flat floor, the range is probably in the 1.5 to 3 m band
and this DSP works. If there is a tonal line sitting on the carrier, more
transmit power will not fix it and the design needs a notch or a carrier offset.
Until that measurement exists, every range figure in this repository is
conditional on an assumption, and the assumption is stated above rather than
hidden.

## Measured results

True output of `python3 simulation.py`, 20 seeds per distance, 64 pings per
measurement. Distances are metres, errors are centimetres.

Link budget at the assumed noise (sigma 0.5):

```
   dist m   echo amp   in-band SNR   after MF    measured PNR
     0.30     0.0937       -9.6 dB       4.2 dB         2.36
     0.50     0.0750      -11.5 dB       2.3 dB         1.89
     0.75     0.0600      -13.5 dB       0.3 dB         1.68
     1.00     0.0500      -15.1 dB      -1.2 dB         1.36
     1.25     0.0429      -16.4 dB      -2.6 dB         1.30
     1.50     0.0375      -17.6 dB      -3.7 dB         1.11
     1.75     0.0333      -18.6 dB      -4.8 dB         1.21
     2.00     0.0300      -19.5 dB      -5.7 dB         1.05
     2.25     0.0273      -20.3 dB      -6.5 dB         1.23
     2.50     0.0250      -21.1 dB      -7.3 dB         1.08
     2.75     0.0231      -21.8 dB      -8.0 dB         1.15
     3.00     0.0214      -22.4 dB      -8.6 dB         1.16
```

Sweep at the assumed noise, sigma 0.5:

```
   true m   median m   med err cm   max err cm   detected
     0.30       0.30          0.1          0.2      100%
     0.50       0.50          0.2          0.4       60%
     0.75       0.75          0.2          0.2       20%
     1.00         --           --           --        0%
     1.25         --           --           --        0%
     1.50         --           --           --        0%
     1.75         --           --           --        0%
     2.00         --           --           --        0%
     2.25         --           --           --        0%
     2.50         --           --           --        0%
     2.75         --           --           --        0%
     3.00         --           --           --        0%
```

Sweep at half the noise, sigma 0.25 (6 dB better):

```
   true m   median m   med err cm   max err cm   detected
     0.30       0.30          0.0          0.1      100%
     0.50       0.50          0.1          0.2      100%
     0.75       0.75          0.1          0.2      100%
     1.00       1.00          0.1          0.3      100%
     1.25       1.25          0.1          0.3       95%
     1.50       1.50          0.1          0.4       60%
     1.75       1.75          0.2          0.3       30%
     2.00       2.00          0.2          0.7       25%
     2.25       2.25          0.0          0.0        5%
     2.50       2.51          0.7          0.7        5%
     2.75       2.75          0.4          0.4        5%
     3.00         --           --           --        0%
```

Sweep at a quarter of the noise, sigma 0.125 (12 dB better):

```
   true m   median m   med err cm   max err cm   detected
     0.30       0.30          0.0          0.1      100%
     0.50       0.50          0.0          0.1      100%
     0.75       0.75          0.0          0.1      100%
     1.00       1.00          0.0          0.1      100%
     1.25       1.25          0.1          0.3      100%
     1.50       1.50          0.0          0.3      100%
     1.75       1.75          0.1          0.2      100%
     2.00       2.00          0.1          0.4      100%
     2.25       2.25          0.1          0.3      100%
     2.50       2.50          0.1          0.3      100%
     2.75       2.75          0.1          0.4       95%
     3.00       3.00          0.1          0.2       95%
```

And the case that started this, a wall at 1.2 m:

```
   sigma    detected   measured m   command
   0.500      0/10         --   ACTION: HOLD_NO_RETURN
   0.250     10/10          1.20   ACTION: MOVE_FORWARD
   0.125     10/10          1.20   ACTION: MOVE_FORWARD
```

## What this proves

The DSP is correct. Where the link budget allows a detection, the measured
distance is within a centimetre of the truth, the peak sits on the right sample,
and the detector stays quiet when there is nothing there.

## What this does not prove

At the noise level assumed here the system reaches about 0.6 m, not 3 m. No
amount of DSP recovers that: matched filtering is already optimal for this
signal and noise, and the tables show the wall is the link budget, not the
code.

The measured scaling is the physics. Echo power falls as 1/d^2, so each 6 dB of
signal-to-noise buys double the range, and the tables show exactly that. A
quarter of the noise, 12 dB, carries the same sweep all the way to 3 m. There
are only three places to find those 12 dB:

- A louder transmitter, or a better reflector. The 0.15/(1+2d) echo model is
  deliberately pessimistic; a real wall at 1 m returns considerably more.
- A longer chirp. 4 ms would give 2BT = 64 instead of 24, worth 4.3 dB, but it
  pushes the blind zone out to 0.69 m, which breaks close-in avoidance.
- More pings. 4x the pings is 6 dB, so 256 instead of 64. At a 50 Hz ping rate
  that is 5 seconds per measurement, too slow to fly on.

The DSP is therefore not "complete" for the stated 3 m goal. It is correct and
it is honest about where it stops.

Nothing here has been validated against a real transducer, a real propeller or a
real wall. The noise model is an assumption. If the real propeller is quieter at
40 kHz than sigma 0.5 implies, the range improves; if it is louder, the range
shrinks. That is the next thing to measure, and it needs hardware.

## Assumptions in the simulation

- Single point reflector, stationary, broadside. No multipath, no surface
  absorption, no target directivity, no Doppler, no direct-path coupling between
  transmitter and receiver.
- Speed of sound fixed at 343 m/s, no temperature or humidity dependence.
- Propeller harmonics fall as 1/k^1.5 and are stationary over a burst.
- The echo is the transmitted chirp, scaled and delayed. No target resonance.
- The blind zone is exactly c*T/2: the receive gate opens when the transmit
  window closes.

## Hardware (not built)

None of this is wired up. It is the plan, not a record.

| Part | Purpose |
| --- | --- |
| 40 kHz transducers | transmit and receive |
| low-noise preamp | bring the echo up to the ADC |
| ESP32-S3 or Teensy 4.0 | 100 kHz+ sampling, runs the DSP |
| Crazyflie 2.1 | airframe |

## Budget

The DSP pipeline and the simulation are done, in this repository, for nothing.
The remaining lines are hardware only:

- $250 - Crazyflie 2.1 development drone.
- $200 - 40 kHz transducers and low-noise preamps.
- $150 - edge board with a 100 kHz+ ADC.
- $300 - hardware integration, 3D-printed acoustic shielding, smoke-chamber
  testing.

Total: $900. The firmware port is not priced here because it has not been
started and its size is not yet known.

## Roadmap

- [x] Causal DSP pipeline (`dsp.py`), self-tested
- [x] Synthetic scene and measured accuracy sweep (`scene.py`, `simulation.py`)
- [ ] Measure the real motor and propeller noise floor at 36-44 kHz, props-off
      then props-on. This decides the range.
- [ ] Order hardware
- [ ] Port the DSP to C++ for the ESP32/Teensy
- [ ] Flight tests in a smoke-filled room

---

*Build log on X: [@Algo_Architect2](https://x.com)*
