"""Measure actual Tk redraws for a fixed camera sequence on a STEP assembly."""
import argparse
import importlib.util
import json
from pathlib import Path
from statistics import median, quantiles
from time import perf_counter
import tkinter as tk

from cad import read_step
from view import Viewer


def measure(root, cad, viewer_type, frames, navigation):
    view = viewer_type(root, lambda *args, **kwargs: None)
    view.pack(fill="both", expand=True)
    root.update()
    start = perf_counter()
    view.load(cad)
    load_ms = (perf_counter() - start) * 1000
    view.draw()
    root.update_idletasks()
    times, items = [], []
    for i in range(frames):
        view.angle = (-.65 + i*.013, -.50 + i*.004)
        if navigation:
            view.request_interactive()
        start = perf_counter()
        view.draw()
        root.update_idletasks()
        times.append((perf_counter() - start) * 1000)
        items.append(len(view.find_all()))
    view.stop_draw()
    view.destroy()
    return dict(frames=frames, prepare_ms=round(load_ms, 2),
                median_ms=round(median(times), 2), p95_ms=round(quantiles(times, n=20)[18], 2),
                max_ms=round(max(times), 2), median_canvas_items=int(median(items)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    parser.add_argument("--baseline", type=Path)
    parser.add_argument("--baseline-interactive", action="store_true")
    parser.add_argument("--frames", type=int, default=24)
    args = parser.parse_args()
    if args.frames < 20:
        parser.error("Use at least 20 frames for p95.")
    started = perf_counter()
    cad = read_step(args.step)
    parse_seconds = perf_counter() - started
    root = tk.Tk()
    root.geometry("900x640")
    try:
        result = {"step": args.step.name, "step_sha256": cad.sha256, "size": [900, 640],
                  "step_parse_seconds": round(parse_seconds, 3)}
        if args.baseline:
            spec = importlib.util.spec_from_file_location("baseline_view", args.baseline)
            baseline = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(baseline)
            result["baseline"] = measure(root, cad, baseline.Viewer, args.frames, False)
            if args.baseline_interactive:
                result["baseline_interactive"] = measure(root, cad, baseline.Viewer, args.frames, True)
        result["interactive"] = measure(root, cad, Viewer, args.frames, True)
        result["detail"] = measure(root, cad, Viewer, args.frames, False)
        print(json.dumps(result, indent=2))
    finally:
        root.destroy()


if __name__ == "__main__":
    main()
