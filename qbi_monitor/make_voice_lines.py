#!/usr/bin/env python3
"""Generate the spoken alert files into sounds/voice/.

    sudo apt install libttspico-utils        # one-time, provides pico2wave
    python3 -m qbi_monitor.make_voice_lines

Runs offline and writes one .wav per alert. Nothing generates speech at
runtime -- a fault announcement plays a file, so it costs nothing and can't
fail halfway through an emergency.

Every file is yours to replace: drop your own recording at
sounds/voice/<name>.wav (or .mp3) and it wins over the generated one.
"""

import argparse
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

from .voice import VOICE_LINES, VOICE_DIR, resolve_line

ENGINES = ("pico", "espeak")


def have(engine):
    return shutil.which("pico2wave" if engine == "pico" else "espeak-ng") is not None


def pick_engine(preferred):
    """Preferred engine if present, else whatever is, else None."""
    if have(preferred):
        return preferred
    for engine in ENGINES:
        if have(engine):
            return engine
    return None


def synth_pico(text, out_path, lang="en-GB"):
    """pico2wave: natural-sounding, small, offline. Writes 16kHz mono wav."""
    # pico2wave insists on writing to a .wav path it chooses to validate, so
    # generate to a temp file and move it into place.
    with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as tmp:
        tmp_path = Path(tmp.name)
    try:
        subprocess.run(["pico2wave", "-l", lang, "-w", str(tmp_path), text],
                       check=True, capture_output=True, timeout=30)
        shutil.move(str(tmp_path), str(out_path))
        return True
    except Exception as exc:
        tmp_path.unlink(missing_ok=True)
        print(f"  pico2wave failed: {exc}")
        return False


def synth_espeak(text, out_path, speed=150, pitch=45):
    """espeak-ng: robotic but always available where packaged."""
    try:
        subprocess.run(["espeak-ng", "-w", str(out_path),
                        "-s", str(speed), "-p", str(pitch), text],
                       check=True, capture_output=True, timeout=30)
        return True
    except Exception as exc:
        print(f"  espeak-ng failed: {exc}")
        return False


def build_parser():
    p = argparse.ArgumentParser(
        description="Generate spoken alert audio for qbi_monitor.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--engine", choices=ENGINES, default="pico",
                   help="pico2wave (natural, default) or espeak-ng (robotic)")
    p.add_argument("--lang", default="en-GB",
                   help="pico2wave voice, e.g. en-US, en-GB (default en-GB)")
    p.add_argument("--force", action="store_true",
                   help="regenerate lines that already exist")
    p.add_argument("--list", action="store_true",
                   help="show the lines and their file paths, generate nothing")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)

    if args.list:
        return _list()

    engine = pick_engine(args.engine)
    if engine is None:
        _explain_no_engine()
        return 1
    if engine != args.engine:
        print(f"{args.engine} not installed, falling back to {engine}\n")

    VOICE_DIR.mkdir(parents=True, exist_ok=True)
    generated = skipped = failed = 0

    for name, text in VOICE_LINES.items():
        existing = resolve_line(name)
        if existing and not args.force:
            print(f"  skip     {name:18s} (already at {existing.name})")
            skipped += 1
            continue

        out_path = VOICE_DIR / f"{name}.wav"
        print(f'  generate {name:18s} "{text}"')
        ok = (synth_pico(text, out_path, args.lang) if engine == "pico"
              else synth_espeak(text, out_path))
        generated += ok
        failed += (not ok)

    print(f"\n{generated} generated, {skipped} skipped, {failed} failed")
    print(f"in {VOICE_DIR}")
    if generated:
        print("\nCheck them with:")
        print("  python3 -m qbi_monitor.check_battery --test-audio")
    return 1 if failed else 0


def _list():
    print(f"Voice lines (in {VOICE_DIR}):\n")
    for name, text in VOICE_LINES.items():
        path = resolve_line(name)
        status = path.name if path else "MISSING"
        print(f"  {name:18s} {status:24s} \"{text}\"")
    print("\nTo use your own recording, save it as <name>.wav or <name>.mp3")
    print("at the path above -- it takes precedence over a generated file.")
    return 0


def _explain_no_engine():
    print("No text-to-speech engine found.\n")
    print("Install one (pico2wave sounds more natural):")
    print("    sudo apt install libttspico-utils")
    print("    sudo apt install espeak-ng          # alternative, robotic\n")
    print("Or record the lines yourself and save them here:")
    print(f"    {VOICE_DIR}/<name>.wav   (.mp3 also works)\n")
    for name, text in VOICE_LINES.items():
        print(f"    {name + '.wav':28s} \"{text}\"")
    print("\nWithout audio, alerts still print to the console -- nothing breaks.")


if __name__ == "__main__":
    sys.exit(main())
