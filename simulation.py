"""Self-test for the acoustic echo sounder.

    python3 simulation.py

Runs the same distance sweep at three broadband noise levels and prints a table
of measured distance, error and detection rate. No arguments are required.

    python3 simulation.py --seeds 40 --pings 128
    python3 simulation.py --budget-only
    python3 simulation.py --json results/sweep.json

`--json` writes the same numbers the report prints to a file, so the measured
sweep is a committed artifact a reader can diff instead of a table that exists
only in the README. results/sweep.json in this repository was produced by
exactly that command.

There is no hardware, no flight controller and no microphone in this. It is one
chirp, one wall and one propeller model, run through the DSP in dsp.py.
"""

import argparse
import json
import pathlib
import platform
import time

import numpy as np
import scipy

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
    """Detection statistics for every distance, over `seeds` independent runs.

    Rows use the same shape the JSON artifact stores: `median_m` and the two
    error columns are None when nothing was detected at that distance.
    """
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
                "true_m": d,
                "median_m": round(float(d + np.median(errs) / 100.0), 6),
                "median_err_cm": round(float(np.median(np.abs(errs))), 6),
                "max_err_cm": round(float(np.max(np.abs(errs))), 6),
                "rate": round(got / seeds, 3),
            })
        else:
            rows.append({"true_m": d, "median_m": None, "median_err_cm": None,
                         "max_err_cm": None, "rate": 0.0})
    return rows


def print_sweep(rows, sigma, seeds, n_pings, min_pnr):
    print(f"  broadband sigma {sigma:g}   ({n_pings} pings, {seeds} seeds, "
          f"min PNR {min_pnr:g})")
    print("   true m   median m   med err cm   max err cm   detected")
    print("   ------   --------   ----------   ----------   --------")
    for r in rows:
        if r["median_m"] is None:
            print(f"   {r['true_m']:6.2f}   {'--':>8}   {'--':>10}   "
                  f"{'--':>10}   {r['rate']*100:6.0f}%")
        else:
            print(f"   {r['true_m']:6.2f}   {r['median_m']:8.2f}   "
                  f"{r['median_err_cm']:10.1f}   {r['max_err_cm']:10.1f}   "
                  f"{r['rate']*100:6.0f}%")
    print()


def budget_rows(sigma, n_pings, rpm, distances=DISTANCES, fs=scene.FS,
                seeds=6, gate=None, template=None):
    """The link budget this scene implies, next to what the detector measures."""
    if gate is None:
        gate = range_gate(fs)
    if template is None:
        template = dsp.make_template(scene.chirp(fs), fs)
    sig_in = scene.inband_sigma(sigma, fs)
    rows = []
    for d in distances:
        a = scene.echo_amplitude(d)
        snr_in = 10.0 * np.log10((a ** 2 / 2.0) / sig_in ** 2)
        snr_out = 10.0 * np.log10(a ** 2 * scene.CHIRP_S * fs / (2.0 * sigma ** 2))
        pnrs = []
        for s in range(seeds):
            rng = np.random.default_rng(500 + s)
            rx = scene.ping_batch(d, n_pings, fs=fs, sigma=sigma, rpm=rpm, rng=rng)
            power = dsp.integrate_power(
                dsp.correlation_envelope(dsp.bandpass(rx, fs), template)
            )
            lag = int(round(2.0 * d / scene.SPEED_OF_SOUND * fs))
            pnrs.append(power[lag - 2:lag + 3].max() / dsp.noise_level(power, gate))
        rows.append({
            "true_m": d,
            "echo_amp": float(a),
            "inband_snr_db": round(float(snr_in), 6),
            "after_mf_db": round(float(snr_out), 6),
            "measured_pnr": round(float(np.median(pnrs)), 6),
        })
    return rows


def print_budget(sigma, n_pings, min_pnr, rpm, rows, fs=scene.FS):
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
    for r in rows:
        print(f"   {r['true_m']:6.2f}   {r['echo_amp']:8.4f}   "
              f"{r['inband_snr_db']:8.1f} dB   {r['after_mf_db']:7.1f} dB   "
              f"{r['measured_pnr']:10.2f}")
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


def decision_rows(n_pings, min_pnr, rpm, distance=1.20, seeds=10, fs=scene.FS,
                  gate=None, template=None):
    """The case that started all this: a wall at 1.2 m.

    The old pipeline returned NO_ECHO here and the flight code turned that into
    MOVE_FORWARD. Each row is what one noise level actually produces now.
    """
    if gate is None:
        gate = range_gate(fs)
    if template is None:
        template = dsp.make_template(scene.chirp(fs), fs)
    rows = []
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
        else:
            measured, cmd = None, flight.navigation_decision(None)
        rows.append({
            "sigma": sigma,
            "wall_m": distance,
            "seeds": seeds,
            "detected": len(hits),
            "measured_m": None if measured is None else round(measured, 6),
            "command": cmd,
        })
    return rows


def print_decisions(rows, distance=1.20):
    print(f"Flight decision with a wall at {distance:.2f} m")
    print("   sigma    detected   measured m   command")
    print("   -----    --------   ----------   --------------------------")
    for r in rows:
        if r["detected"]:
            print(f"   {r['sigma']:5.3f}    {r['detected']:3d}/{r['seeds']}      "
                  f"{r['measured_m']:8.2f}   {r['command']}")
        else:
            print(f"   {r['sigma']:5.3f}      0/{r['seeds']}         --   "
                  f"{r['command']}")
    print()


def collect(seeds=20, n_pings=64, min_pnr=1.75, rpm=12_000.0, fs=scene.FS,
            distances=DISTANCES, noise_levels=NOISE_LEVELS, noise_trials=60,
            budget_seeds=6, decision_seeds=10, decision_distance=1.20):
    """Everything the report prints, as one dict, so the numbers can be
    committed and diffed instead of living only in a README code block."""
    template = dsp.make_template(scene.chirp(fs), fs)
    gate = range_gate(fs)
    band = dsp.F_HIGH - dsp.F_LOW
    worst_amp, worst_f = scene.worst_inband_harmonic(rpm)
    med, mx = noise_floor(scene.NOISE_SIGMA, n_pings, rpm, trials=noise_trials,
                          fs=fs, gate=gate, template=template)
    return {
        "script": "simulation.py",
        "args": {"seeds": seeds, "pings": n_pings, "min_pnr": min_pnr,
                 "rpm": rpm},
        "environment": {"python": platform.python_version(),
                        "numpy": np.__version__, "scipy": scipy.__version__},
        "scene": {
            "fs_hz": fs,
            "chirp_s": scene.CHIRP_S,
            "chirp_f0_hz": scene.CHIRP_F0,
            "chirp_f1_hz": scene.CHIRP_F1,
            "listen_s": scene.LISTEN_S,
            "speed_of_sound_m_s": scene.SPEED_OF_SOUND,
            "blind_zone_m": round(scene.min_range(), 6),
            "range_per_sample_m": round(scene.SPEED_OF_SOUND / (2.0 * fs), 9),
            "gate_samples": list(gate),
            "noise_sigma": scene.NOISE_SIGMA,
            "inband_sigma": round(scene.inband_sigma(scene.NOISE_SIGMA, fs), 6),
            "worst_inband_harmonic_amp": round(float(worst_amp), 6),
            "worst_inband_harmonic_hz": worst_f,
            "matched_gain_2bt": round(2.0 * band * scene.CHIRP_S, 3),
            "matched_gain_db": round(float(10.0 * np.log10(2.0 * band
                                                           * scene.CHIRP_S)), 2),
        },
        "budget": budget_rows(scene.NOISE_SIGMA, n_pings, rpm, distances,
                              fs=fs, seeds=budget_seeds, gate=gate,
                              template=template),
        "noise_only_gate": {"trials": noise_trials, "pings": n_pings,
                            "pnr_median": round(med, 3),
                            "pnr_max": round(mx, 3),
                            "threshold": min_pnr},
        "sweeps": [{"sigma": s,
                    "rows": sweep(s, distances=distances, seeds=seeds,
                                  n_pings=n_pings, min_pnr=min_pnr, rpm=rpm,
                                  fs=fs, template=template, gate=gate)}
                   for s in noise_levels],
        "decisions": decision_rows(n_pings, min_pnr, rpm,
                                   distance=decision_distance,
                                   seeds=decision_seeds, fs=fs, gate=gate,
                                   template=template),
    }


def print_report(result, budget_only=False):
    """Print the report from a `collect()` dict. Byte-for-byte the text the
    README tables were copied from."""
    args = result["args"]
    sc = result["scene"]
    print()
    print("Acoustic echo sounder - synthetic self-test")
    print("=" * 62)
    print(f"propeller {args['rpm']:.0f} RPM, blade pass "
          f"{scene.blade_pass_hz(args['rpm']):.0f} Hz; harmonics inside the "
          f"passband: {sc['worst_inband_harmonic_amp']:.4f} "
          f"(noise sigma {sc['inband_sigma']:.4f})")
    print(f"gate {sc['gate_samples'][0]}-{sc['gate_samples'][1]} samples, "
          f"blind zone below {sc['blind_zone_m']:.2f} m")
    print()

    print_budget(sc["noise_sigma"], args["pings"], args["min_pnr"], args["rpm"],
                 result["budget"])
    gate_floor = result["noise_only_gate"]
    print(f"  noise-only gate, {args['pings']} pings, "
          f"{gate_floor['trials']} runs: PNR median "
          f"{gate_floor['pnr_median']:.2f}, max {gate_floor['pnr_max']:.2f}")
    print(f"  threshold {args['min_pnr']:g} sits above that, so a detection is not a")
    print("  noise peak. Lower it and the far distances fill with false hits.")
    print()
    if budget_only:
        return

    print("Measured distance error versus true distance")
    print("=" * 62)
    for entry in result["sweeps"]:
        print_sweep(entry["rows"], entry["sigma"], args["seeds"], args["pings"],
                    args["min_pnr"])

    print_decisions(result["decisions"],
                    distance=result["decisions"][0]["wall_m"])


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
    ap.add_argument("--json", dest="json_path", metavar="PATH",
                    help="write the measured numbers to PATH as JSON "
                         "(results/sweep.json was made with this)")
    args = ap.parse_args()

    t0 = time.time()
    result = collect(seeds=args.seeds, n_pings=args.pings,
                     min_pnr=args.min_pnr, rpm=args.rpm)
    print_report(result, budget_only=args.budget_only)
    print(f"elapsed {time.time() - t0:.1f} s")

    if args.json_path:
        out = pathlib.Path(args.json_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, indent=2) + "\n")
        print(f"wrote {out}")


if __name__ == "__main__":
    main()
