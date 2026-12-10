"""Interactively prepare a SLURM array job that runs `postprocess-recording` on
every recording listed in a manifest, split across several jobs.

Usage: `postprocess-on-scitas manifest.txt [postprocess-recording args...]`

The manifest lists one recording directory per line (blank lines and lines
starting with `#` are ignored). Any arguments after the manifest are passed on
to `postprocess-recording` unchanged. This tool only writes the job script; the
user checks and submits it.

Each recording is processed in a temporary directory on the compute node's
local disk: zipped data folders are decompressed there, unzipped ones are
symlinked, and an existing `postprocessed/` is copied there first so
`--overwrite` and `--start-from` behave as they would in place. When done,
`postprocessed/` replaces the one in the recording directory.
"""

import argparse
import math
import shlex
import sys
from datetime import datetime
from pathlib import Path

import tyro

from spotlight.postprocessing.cli.postprocess_recording import PostprocessingParams

REQUIRED_DATA_FOLDERS = ["metadata", "stage_position", "behavior_images"]
OPTIONAL_DATA_FOLDERS = ["muscle_images"]  # Absent in behavior-only recordings

JOB_SCRIPT_BODY = r"""
set -euo pipefail

echo "[$(date)] Starting job on $(hostname)"
module load gcc ffmpeg
source "$VENV_ACTIVATE_SCRIPT"

# Assign workload: lines [start_line, end_line) of the manifest
start_line=$(( SLURM_ARRAY_TASK_ID * TRIALS_PER_JOB + 1 ))
end_line=$(( start_line + TRIALS_PER_JOB ))
echo "[$(date)] Assigned to lines [$start_line, $end_line) of the manifest"

# Work on the node's own /tmp (faster than the mounted NAS)
tmp_basedir=$(mktemp -d)
trap 'rm -rf "$tmp_basedir"' EXIT

# Read the trials up front: reading the manifest in the loop itself would let
# anything inside it that reads stdin (e.g. ffmpeg) eat part of the manifest
mapfile -t trial_dirs < <(sed -n "${start_line},$(( end_line - 1 ))p" "$MANIFEST_FILE")
n_failed=0
for trial_dir in "${trial_dirs[@]}"; do
    tmp_dir=$(mktemp -d -p "$tmp_basedir")

    echo "[$(date)] Preparing inputs for $trial_dir"
    pids=()
    for folder in "${DATA_FOLDERS[@]}"; do
        if [[ -d "$trial_dir/$folder" ]]; then
            ln -s "$trial_dir/$folder" "$tmp_dir/$folder"
        elif [[ -f "$trial_dir/$folder.zip" ]]; then
            unzip -q "$trial_dir/$folder.zip" -d "$tmp_dir" &
            pids+=($!)
        fi
    done
    if [[ -d "$trial_dir/postprocessed" ]]; then
        cp -r "$trial_dir/postprocessed" "$tmp_dir/postprocessed" &
        pids+=($!)
    fi
    unzip_ok=1
    for pid in "${pids[@]}"; do
        wait "$pid" || unzip_ok=0
    done

    echo "[$(date)] Postprocessing $trial_dir"
    if (( unzip_ok )) \
        && postprocess-recording "$tmp_dir" "${POSTPROCESS_ARGS[@]}" \
        && cp -r "$tmp_dir/postprocessed" "$trial_dir/postprocessed.new" \
        && rm -rf "$trial_dir/postprocessed" \
        && mv "$trial_dir/postprocessed.new" "$trial_dir/postprocessed"; then
        echo "[$(date)] All done for $trial_dir"
    else
        echo "[$(date)] FAILED: $trial_dir"
        echo "$trial_dir" >> failed_trials.txt
        n_failed=$(( n_failed + 1 ))
    fi
    rm -rf "$tmp_dir"
done

echo "[$(date)] All trials processed, $n_failed failed"
(( n_failed == 0 ))
"""


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "manifest", type=Path, help="Recording directories, one per line."
    )
    parser.add_argument(
        "postprocess_args",
        nargs=argparse.REMAINDER,
        help="Arguments passed on to postprocess-recording.",
    )
    args = parser.parse_args()

    venv_activate_script = Path(sys.prefix) / "bin" / "activate"
    if not venv_activate_script.is_file():
        sys.exit(f"This tool must run from a virtual environment ({sys.prefix=}).")

    recordings = _read_manifest(args.manifest)
    print("Checking recordings in the manifest ...")
    _check_recordings(recordings)
    # Catch typos in the postprocessing arguments now, not after queueing
    params = tyro.cli(
        PostprocessingParams, args=[str(recordings[0]), *args.postprocess_args]
    )
    n_postprocessed = sum((r / "postprocessed").is_dir() for r in recordings)
    if n_postprocessed > 0 and not params.overwrite:
        sys.exit(
            f"{n_postprocessed} recordings already have postprocessed/. Pass "
            "--overwrite to proceed anyway."
        )

    n_zipped = sum(_needs_decompression(r) for r in recordings)
    if n_zipped > 0:
        question = (
            f"{n_zipped} recordings contain zipped data folders (e.g., "
            + ", ".join(
                f"{f}.zip" for f in REQUIRED_DATA_FOLDERS + OPTIONAL_DATA_FOLDERS
            )
            + "). Should I decompress them at the start of each postprocessing run "
            "(y/n)?"
        )
        if not _ask_yes_no(question):
            sys.exit("Quitting.")

    n_jobs = _ask(
        f"{len(recordings)} recordings found in the manifest. How many SLURM jobs "
        "would you like to split the workload into?",
        int,
    )
    trials_per_job = math.ceil(len(recordings) / n_jobs)
    # Rounding up the per-job workload can leave trailing jobs with nothing to do
    n_jobs = math.ceil(len(recordings) / trials_per_job)
    print(
        f"I will split the workload into {n_jobs} SLURM jobs "
        f"({trials_per_job} recordings each).\n"
    )
    n_cores = _ask("How many cores would you like to allocate to each job?", int)
    mem_gb = _ask(
        "How much memory (in GB) would you like to allocate to each job?", int
    )
    walltime_h = _ask("What should the walltime for each job be (in hours)?", float)

    timestamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    default_workdir = Path.home() / f"spotlight_postprocessing_{timestamp}"
    workdir_str = input(
        "What directory should I use for the job files and logs (leave empty to "
        f"use default: {default_workdir})?\n>>> "
    ).strip()
    workdir = (
        Path(workdir_str).expanduser().resolve() if workdir_str else default_workdir
    )
    if workdir.exists() and any(workdir.iterdir()):
        sys.exit(f"{workdir} already exists and is not empty. Quitting.")

    (workdir / "logs").mkdir(parents=True, exist_ok=True)
    manifest_copy = workdir / "manifest.txt"
    manifest_copy.write_text("".join(f"{r}\n" for r in recordings))
    job_script = workdir / "postprocess.sbatch"
    job_script.write_text(
        _make_job_header(
            n_jobs=n_jobs,
            n_cores=n_cores,
            mem_gb=mem_gb,
            walltime_h=walltime_h,
            trials_per_job=trials_per_job,
            venv_activate_script=venv_activate_script,
            postprocess_args=args.postprocess_args,
        )
        + JOB_SCRIPT_BODY
    )

    print(
        f"\nI have created job file {job_script}. Please check it and submit it "
        f"yourself with:\n    cd {shlex.quote(str(workdir))} && sbatch "
        f"{job_script.name}"
    )


def _read_manifest(manifest: Path) -> list[Path]:
    lines = [line.strip() for line in manifest.read_text().splitlines()]
    recordings = [
        Path(line).expanduser().resolve()
        for line in lines
        if line and not line.startswith("#")
    ]
    if not recordings:
        sys.exit(f"No recordings found in {manifest}.")
    return recordings


def _check_recordings(recordings: list[Path]) -> None:
    """Exit with a list of problems unless every recording directory has each
    required data folder, either as a directory or as a zip file."""
    errors = []
    for recording in recordings:
        if not recording.is_dir():
            errors.append(f"{recording} is not a directory.")
            continue
        for folder in REQUIRED_DATA_FOLDERS:
            if not (
                (recording / folder).is_dir() or _zip_path(recording, folder).is_file()
            ):
                errors.append(f"{recording} has neither {folder}/ nor {folder}.zip.")
    if errors:
        sys.exit("Invalid recordings:\n" + "\n".join(f"  - {e}" for e in errors))


def _zip_path(recording: Path, folder: str) -> Path:
    return recording / f"{folder}.zip"


def _needs_decompression(recording: Path) -> bool:
    """Whether any data folder is only available zipped (a directory, if
    present, is used instead of the zip file)."""
    return any(
        not (recording / f).is_dir() and _zip_path(recording, f).is_file()
        for f in REQUIRED_DATA_FOLDERS + OPTIONAL_DATA_FOLDERS
    )


def _ask[T](question: str, type_: type[T]) -> T:
    """Ask until the user enters a positive number of type `type_`."""
    while True:
        answer = input(f"{question}\n>>> ").strip()
        try:
            value = type_(answer)
        except ValueError:
            value = None
        if value is not None and value > 0:
            print()
            return value
        print(f"Please enter a positive {type_.__name__}.")


def _ask_yes_no(question: str) -> bool:
    while True:
        answer = input(f"{question}\n>>> ").strip().lower()
        if answer in ("y", "yes", "n", "no"):
            print()
            return answer.startswith("y")
        print("Please enter y or n.")


def _make_job_header(
    n_jobs: int,
    n_cores: int,
    mem_gb: int,
    walltime_h: float,
    trials_per_job: int,
    venv_activate_script: Path,
    postprocess_args: list[str],
) -> str:
    walltime_min = math.ceil(walltime_h * 60)
    walltime = f"{walltime_min // 60}:{walltime_min % 60:02d}:00"
    data_folders = " ".join(REQUIRED_DATA_FOLDERS + OPTIONAL_DATA_FOLDERS)
    q = shlex.quote
    return f"""#!/bin/bash -l

#SBATCH --job-name postprocessing
#SBATCH --nodes 1
#SBATCH --ntasks 1
#SBATCH --cpus-per-task {n_cores}
#SBATCH --mem {mem_gb}G
#SBATCH --time {walltime}
#SBATCH --partition standard
#SBATCH --qos serial
#SBATCH --output logs/%A-%a.log
#SBATCH --array 0-{n_jobs - 1}

# Generated by postprocess-on-scitas
MANIFEST_FILE="manifest.txt"
TRIALS_PER_JOB={trials_per_job}
DATA_FOLDERS=({data_folders})
VENV_ACTIVATE_SCRIPT={q(str(venv_activate_script))}
POSTPROCESS_ARGS=({shlex.join(postprocess_args)})
"""


if __name__ == "__main__":
    main()
