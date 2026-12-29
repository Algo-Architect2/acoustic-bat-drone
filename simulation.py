"""Self-test for the acoustic echo sounder.

    python3 simulation.py

Runs the same distance sweep at three broadband noise levels and prints a table
of measured distance, error and detection rate. No arguments are required.

    python3 simulation.py --seeds 40 --pings 128
    python3 simulation.py --budget-only

There is no hardware, no flight controller and no microphone in this. It is one
chirp, one wall and one propeller model, run through the DSP in dsp.py.
"""

import argparse
import time

import numpy as np

import dsp
import obstacle_avoidance as flight
import scene

DISTANCES = (0.3, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5, 2.75, 3.0)
NOISE_LEVELS = (0.5, 0.25, 0.125)


def range_gate(fs=scene.FS, duration=scene.CHIRP_S, max_range=scene.MAX_RANGE_M,
               speed=scene.SPEED_OF_SOUND):
    """Samples to search: from the end of the transmit window (the blind zone)
    out to the longest range we care about."""
    return (int(round(duration * fs)),
            int(round(2.0 * max_range / speed * fs)))


def measure(true_distance, sigma, n_pings, min_pnr, rpm, seed,
            fs=scene.FS, gate=None, template=None):
    """One measurement: build P pings, run the receive chain, detect."""
    if gate is None:
        gate = range_gate(fs)
    if template is None:
        template = dsp.make_template(scene.chirp(fs), fs)
    rng = np.random.default_rng(seed)
    rx = scene.ping_batch(true_distance, n_pings, fs=fs, sigma=sigma, rpm=rpm,
                          rng=rng)
    power = dsp.integrate_power(
        dsp.correlation_envelope(dsp.bandpass(rx, fs), template)
    )
    return dsp.detect(power, gate, fs, min_pnr, scene.SPEED_OF_SOUND)


def sweep(sigma, distances=DISTANCES, seeds=20, n_pings=64, min_pnr=1.75,
          rpm=12_000.0, fs=scene.FS, template=None, gate=None):
    """Detection statistics for every distance, over `seeds` independent runs."""
    if gate is None:
        gate = range_gate(fs)
    if template is None:
        template = dsp.make_template(scene.chirp(fs), fs)
    rows = []
    for d in distances:
        got, errs = 0, []
        for s in range(seeds):
            det = measure(d, sigma, n_pings, min_pnr, rpm, 1000 * s + 7,
                          fs=fs, gate=gate, template=template)
            if det is not None:
                got += 1
                errs.append((det["distance_m"] - d) * 100.0)  # cm
        if errs:
            rows.append({
                "true": d,
                "median": d + np.median(errs) / 100.0,
                "median_err_cm": float(np.median(np.abs(errs))),
                "max_err_cm": float(np.max(np.abs(errs))),
                "rate": got / seeds,
            })
        else:
            rows.append({"true": d, "median": float("nan"),
                         "median_err_cm": float("nan"),
                         "max_err_cm": float("nan"), "rate": 0.0})
    return rows


def print_sweep(rows, sigma, seeds, n_pings, min_pnr):
    print(f"  broadband sigma {sigma:g}   ({n_pings} pings, {seeds} seeds, "
          f"min PNR {min_pnr:g})")
    print("   true m   median m   med err cm   max err cm   detected")
    print("   ------   --------   ----------   ----------   --------")
    for r in rows:
        if r["rate"] == 0.0:
            print(f"   {r['true']:6.2f}   {'--':>8}   {'--':>10}   "
                  f"{'--':>10}   {r['rate']*100:6.0f}%")
        else:
            print(f"   {r['true']:6.2f}   {r['median']:8.2f}   "
                  f"{r['median_err_cm']:10.1f}   {r['max_err_cm']:10.1f}   "
                  f"{r['rate']*100:6.0f}%")
    print()


def budget(sigma, n_pings, min_pnr, rpm, distances=DISTANCES, fs=scene.FS):
    """The link budget this scene implies, next to what the detector needs."""
    band = dsp.F_HIGH - dsp.F_LOW
    gain_db = 10.0 * np.log10(2.0 * band * scene.CHIRP_S)
    sig_in = scene.inband_sigma(sigma, fs)
    print(f"  noise model      white Gaussian, sigma {sigma:g} over 0..{fs//2000} kHz")
    print(f"  in-band sigma    {sig_in:.4f} in the {band/1000:g} kHz passband")
    print(f"  chirp            {scene.CHIRP_S*1e3:g} ms, {scene.CHIRP_F0/1000:g}-"
          f"{scene.CHIRP_F1/1000:g} kHz, min range {scene.min_range():.2f} m")
    print(f"  matched gain     2BT = {2*band*scene.CHIRP_S:.0f} "
          f"({gain_db:.1f} dB)")
    print()
    print("   dist m   echo amp   in-band SNR   after MF    measured PNR")
    print("   ------   --------   -----------   ---------   ------------")
    gate = range_gate(fs)
    template = dsp.make_template(scene.chirp(fs), fs)
    for d in distances:
        a = scene.echo_amplitude(d)
        snr_in = 10.0 * np.log10((a**2 / 2.0) / sig_in**2)
        snr_out = 10.0 * np.log10(a**2 * scene.CHIRP_S * fs / (2.0 * sigma**2))
        pnrs = []
        for s in range(6):
            rng = np.random.default_rng(500 + s)
            rx = scene.ping_batch(d, n_pings, fs=fs, sigma=sigma, rpm=rpm, rng=rng)
            power = dsp.integrate_power(
                dsp.correlation_envelope(dsp.bandpass(rx, fs), template)
            )
            lag = int(round(2.0 * d / scene.SPEED_OF_SOUND * fs))
            pnrs.append(power[lag - 2:lag + 3].max() / dsp.noise_level(power, gate))
        print(f"   {d:6.2f}   {a:8.4f}   {snr_in:8.1f} dB   {snr_out:7.1f} dB   "
              f"{np.median(pnrs):10.2f}")
    print()


def noise_floor(sigma, n_pings, rpm, trials=60, fs=scene.FS, gate=None,
                template=None):
    """What the detector statistic reads on a gate that contains no echo.

    This is the number the threshold has to clear, so it is measured on every
    run rather than asserted.
    """
    if gate is None:
        gate = range_gate(fs)
    if template is None:
        template = dsp.make_template(scene.chirp(fs), fs)
    vals = []
    for s in range(trials):
        rng = np.random.default_rng(31_000 + s)
        rx = scene.ping_batch(None, n_pings, fs=fs, sigma=sigma, rpm=rpm, rng=rng)
        power = dsp.integrate_power(
            dsp.correlation_envelope(dsp.bandpass(rx, fs), template)
        )
        vals.append(power[gate[0]:gate[1]].max() / dsp.noise_level(power, gate))
    return float(np.median(vals)), float(np.max(vals))


def decision_demo(n_pings, min_pnr, rpm, distance=1.20, seeds=10, fs=scene.FS,
                  gate=None, template=None):
    """The case that started all this: a wall at 1.2 m.

    The old pipeline returned NO_ECHO here and the flight code turned that into
    MOVE_FORWARD. Show what each noise level actually produces now.
    """
    print(f"Flight decision with a wall at {distance:.2f} m")
    print("   sigma    detected   measured m   command")
    print("   -----    --------   ----------   --------------------------")
    for sigma in NOISE_LEVELS:
        hits = []
        for s in range(seeds):
            det = measure(distance, sigma, n_pings, min_pnr, rpm, 4000 + s,
                          fs=fs, gate=gate, template=template)
            if det is not None:
                hits.append(det)
        if hits:
            measured = float(np.median([h["distance_m"] for h in hits]))
            cmd = flight.navigation_decision({"distance_m": measured})
            print(f"   {sigma:5.3f}    {len(hits):3d}/{seeds}      {measured:8.2f}   {cmd}")
        else:
            print(f"   {sigma:5.3f}      0/{seeds}         --   "
                  f"{flight.navigation_decision(None)}")
    print()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=20,
                    help="random seeds per distance (default 20)")
    ap.add_argument("--pings", type=int, default=64,
                    help="pings integrated per measurement (default 64)")
    ap.add_argument("--min-pnr", type=float, default=1.75,
                    help="required peak-to-noise ratio (default 1.75)")
    ap.add_argument("--rpm", type=float, default=12_000.0,
                    help="propeller speed for the noise model (default 12000)")
    ap.add_argument("--budget-only", action="store_true",
                    help="print the link budget and exit")
    args = ap.parse_args()

    t0 = time.time()
    fs = scene.FS
    template = dsp.make_template(scene.chirp(fs), fs)
    gate = range_gate(fs)

    print()
    print("Acoustic echo sounder - synthetic self-test")
    print("=" * 62)
    print(f"propeller {args.rpm:.0f} RPM, blade pass "
          f"{scene.blade_pass_hz(args.rpm):.0f} Hz; harmonics inside the "
          f"passband: {scene.worst_inband_harmonic(args.rpm)[0]:.4f} "
          f"(noise sigma {scene.inband_sigma(scene.NOISE_SIGMA):.4f})")
    print(f"gate {gate[0]}-{gate[1]} samples, blind zone below "
          f"{scene.min_range():.2f} m")
    print()

    budget(scene.NOISE_SIGMA, args.pings, args.min_pnr, args.rpm)
    med, mx = noise_floor(scene.NOISE_SIGMA, args.pings, args.rpm,
                          template=template, gate=gate)
    print(f"  noise-only gate, {args.pings} pings, 60 runs: PNR median {med:.2f}, "
          f"max {mx:.2f}")
    print(f"  threshold {args.min_pnr:g} sits above that, so a detection is not a")
    print("  noise peak. Lower it and the far distances fill with false hits.")
    print()
    if args.budget_only:
        return

    print("Measured distance error versus true distance")
    print("=" * 62)
    for sigma in NOISE_LEVELS:
        rows = sweep(sigma, seeds=args.seeds, n_pings=args.pings,
                     min_pnr=args.min_pnr, rpm=args.rpm, template=template,
                     gate=gate)
        print_sweep(rows, sigma, args.seeds, args.pings, args.min_pnr)

    decision_demo(args.pings, args.min_pnr, args.rpm, template=template,
                  gate=gate)
    print(f"elapsed {time.time() - t0:.1f} s")


if __name__ == "__main__":
    main()
