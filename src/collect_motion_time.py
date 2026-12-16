
"""
IOM600 - PROJECT 1
ROBOT MOTION TIME PREDICTION

Automated experimental data collection.
ABB RobotStudio virtual simulation only.
"""

# ============================================================
# 1. IMPORT LIBRARIES
# ============================================================

import csv
import json
import math
import os
import random
import sys
import time

from pathlib import Path
from datetime import datetime
from itertools import product


# ============================================================
# 2. PROJECT CONFIGURATION
# ============================================================

PROJECT_ROOT = Path(__file__).resolve().parents[1]

if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from robot_api import Robot


# ============================================================
# 3. EXPERIMENTAL CONFIGURATION
# ============================================================

HOST = "http://localhost:80"
RANDOM_SEED = 42

TOOL = "tool0"
N_PAIRS = 50
SAMPLING_FRACTION = 0.40

SPEEDS = {
    "v500": 500,
    "v1000": 1000,
    "v2000": 2000,
    "v3000": 3000,
}

MAX_EXPERIMENTAL_LOAD_KG = 4.25

LOAD_FRACTIONS = [
    0.00,
    0.25,
    0.50,
    0.75,
    1.00,
]

LOADS_KG = [
    round(MAX_EXPERIMENTAL_LOAD_KG * fraction, 4)
    for fraction in LOAD_FRACTIONS
]

JOINT_LIMITS_DEG = [
    (-170, 170),
    (-100, 130),
    (-200, 70),
    (-270, 270),
    (-130, 130),
    (-400, 400),
]


# ============================================================
# 4. LOCAL DATA STORAGE
# ============================================================

DATA_ROOT = (
    Path.home()
    / "Documents"
    / "IOM600_Experimental_Data"
)

RAW_DATA_DIR = DATA_ROOT / "data" / "raw"
PROCESSED_DATA_DIR = DATA_ROOT / "data" / "processed"
LOG_DIR = DATA_ROOT / "logs"
RESULTS_DIR = DATA_ROOT / "results"

for directory in [
    RAW_DATA_DIR,
    PROCESSED_DATA_DIR,
    LOG_DIR,
    RESULTS_DIR,
]:
    directory.mkdir(
        parents=True,
        exist_ok=True
    )

DATA_FILE = (
    RAW_DATA_DIR / "motion_time_dataset.csv"
)

LOG_FILE = (
    LOG_DIR / "motion_time_failures.csv"
)

PLAN_FILE = (
    RESULTS_DIR / "motion_time_experimental_plan.json"
)

SUMMARY_FILE = (
    RESULTS_DIR / "motion_time_collection_summary.json"
)

LOCK_FILE = (
    LOG_DIR / "motion_time_collection.lock"
)


# ============================================================
# 5. DATASET COLUMN DEFINITIONS
# ============================================================

DATA_FIELDS = [
    "sample_id",
    "pair_id",
    "timestamp",

    "start_j1",
    "start_j2",
    "start_j3",
    "start_j4",
    "start_j5",
    "start_j6",

    "end_j1",
    "end_j2",
    "end_j3",
    "end_j4",
    "end_j5",
    "end_j6",

    "start_x_mm",
    "start_y_mm",
    "start_z_mm",

    "end_x_mm",
    "end_y_mm",
    "end_z_mm",

    "speed_command",
    "velocity_mm_s",
    "load_kg",

    "tcp_distance_mm",

    "delta_j1",
    "delta_j2",
    "delta_j3",
    "delta_j4",
    "delta_j5",
    "delta_j6",

    "total_joint_displacement_deg",
    "max_joint_displacement_deg",

    "movement_time_s",
]

LOG_FIELDS = [
    "sample_id",
    "pair_id",
    "timestamp",
    "speed_command",
    "load_kg",
    "reason",
]


# ============================================================
# 6. GENERAL UTILITY FUNCTIONS
# ============================================================

def timestamp():
    return datetime.now().astimezone().isoformat()


def format_duration(seconds):

    seconds = max(0, int(seconds))

    hours, remainder = divmod(seconds, 3600)
    minutes, seconds = divmod(remainder, 60)

    return (
        f"{hours:02d}:"
        f"{minutes:02d}:"
        f"{seconds:02d}"
    )


def print_heading(title):

    print("\n" + "=" * 80)
    print(title)
    print("=" * 80)


def save_json(file_path, content):

    temporary_file = file_path.with_suffix(
        file_path.suffix + ".tmp"
    )

    with temporary_file.open(
        "w",
        encoding="utf-8"
    ) as file:

        json.dump(content, file, indent=4)

        file.flush()
        os.fsync(file.fileno())

    os.replace(temporary_file, file_path)


# ============================================================
# 7. CSV INITIALIZATION AND SAVING
# ============================================================

def initialise_csv(file_path, fieldnames):

    if file_path.exists() and file_path.stat().st_size > 0:

        with file_path.open(
            "r",
            newline="",
            encoding="utf-8"
        ) as file:

            reader = csv.reader(file)

            existing_header = next(reader, None)

        if existing_header != fieldnames:

            raise ValueError(
                f"CSV header mismatch: {file_path}"
            )

        print(f"Existing CSV preserved: {file_path.name}")

    else:

        with file_path.open(
            "w",
            newline="",
            encoding="utf-8"
        ) as file:

            writer = csv.DictWriter(
                file,
                fieldnames=fieldnames
            )

            writer.writeheader()

            file.flush()
            os.fsync(file.fileno())

        print(f"Created: {file_path.name}")


def append_row(file_path, fieldnames, row):

    if set(row) != set(fieldnames):

        raise ValueError(
            "Record columns do not match CSV columns."
        )

    with file_path.open(
        "a",
        newline="",
        encoding="utf-8"
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=fieldnames
        )

        writer.writerow(row)

        file.flush()
        os.fsync(file.fileno())


def initialise_dataset():

    initialise_csv(
        DATA_FILE,
        DATA_FIELDS
    )

    initialise_csv(
        LOG_FILE,
        LOG_FIELDS
    )


# ============================================================
# 8. RANDOM JOINT POSITION GENERATION
# ============================================================

def calculate_sampling_limits():

    sampling_limits = []

    for lower, upper in JOINT_LIMITS_DEG:

        midpoint = (lower + upper) / 2

        half_range = (
            (upper - lower)
            * SAMPLING_FRACTION
            / 2
        )

        sampling_limits.append(
            (
                midpoint - half_range,
                midpoint + half_range
            )
        )

    return sampling_limits


def generate_joint_position(rng, limits):

    return [
        round(rng.uniform(lower, upper), 2)
        for lower, upper in limits
    ]


def validate_joint_position(position):

    if len(position) != 6:
        return False

    limits = calculate_sampling_limits()

    for angle, (lower, upper) in zip(
        position,
        limits
    ):

        if not math.isfinite(angle):
            return False

        if not lower <= angle <= upper:
            return False

    return True


def generate_pairs():

    rng = random.Random(RANDOM_SEED)

    limits = calculate_sampling_limits()

    pairs = []

    for pair_id in range(1, N_PAIRS + 1):

        start = generate_joint_position(
            rng,
            limits
        )

        end = generate_joint_position(
            rng,
            limits
        )

        if not validate_joint_position(start):

            raise ValueError(
                "Invalid start joint configuration."
            )

        if not validate_joint_position(end):

            raise ValueError(
                "Invalid end joint configuration."
            )

        pairs.append({
            "pair_id": pair_id,
            "start": start,
            "end": end,
        })

    return pairs


# ============================================================
# 9. EXPERIMENTAL PLAN GENERATION
# ============================================================

def build_experimental_plan(pairs):

    plan = []

    rng = random.Random(RANDOM_SEED + 1)

    for pair in pairs:

        pair_experiments = []

        for speed, fraction in product(
            SPEEDS.keys(),
            LOAD_FRACTIONS
        ):

            load = round(
                MAX_EXPERIMENTAL_LOAD_KG * fraction,
                4
            )

            sample_id = (
                f"P{pair['pair_id']:04d}_"
                f"{speed}_"
                f"L{fraction:.2f}"
            )

            pair_experiments.append({
                "sample_id": sample_id,
                "pair_id": pair["pair_id"],
                "start": pair["start"].copy(),
                "end": pair["end"].copy(),
                "speed_command": speed,
                "velocity_mm_s": SPEEDS[speed],
                "load_kg": load,
            })

        # Randomize conditions within each pair.
        rng.shuffle(pair_experiments)

        plan.extend(pair_experiments)

    return plan


def validate_experimental_plan(plan):

    expected = (
        N_PAIRS
        * len(SPEEDS)
        * len(LOADS_KG)
    )

    if len(plan) != expected:

        raise ValueError(
            "Incorrect experimental plan size."
        )

    sample_ids = {
        experiment["sample_id"]
        for experiment in plan
    }

    if len(sample_ids) != expected:

        raise ValueError(
            "Duplicate sample IDs detected."
        )

    for experiment in plan:

        if not validate_joint_position(
            experiment["start"]
        ):
            raise ValueError("Invalid start position.")

        if not validate_joint_position(
            experiment["end"]
        ):
            raise ValueError("Invalid end position.")

        if experiment["speed_command"] not in SPEEDS:
            raise ValueError("Invalid speed.")

        if experiment["load_kg"] not in LOADS_KG:
            raise ValueError("Invalid payload.")

    repeated_plan = build_experimental_plan(
        generate_pairs()
    )

    if plan != repeated_plan:

        raise ValueError(
            "Experimental plan is not reproducible."
        )

    print(f"Position pairs: {N_PAIRS}")
    print(f"Velocity levels: {len(SPEEDS)}")
    print(f"Payload levels: {len(LOADS_KG)}")
    print(f"Planned observations: {expected}")
    print("Experimental plan validation: PASSED")


# ============================================================
# 10. EXPERIMENT MANIFEST
# ============================================================

def verify_or_save_plan(plan):

    manifest = {
        "random_seed": RANDOM_SEED,
        "position_pairs": N_PAIRS,
        "sampling_fraction": SAMPLING_FRACTION,
        "joint_limits_deg": [
            list(limits)
            for limits in JOINT_LIMITS_DEG
        ],
        "tool": TOOL,
        "speeds": SPEEDS,
        "loads_kg": LOADS_KG,
        "dataset_columns": DATA_FIELDS,
        "experiments": plan,
    }

    if PLAN_FILE.exists():

        with PLAN_FILE.open(
            "r",
            encoding="utf-8"
        ) as file:

            previous_manifest = json.load(file)

        if previous_manifest != manifest:

            raise RuntimeError(
                "Experimental configuration changed. "
                "Existing dataset cannot be resumed "
                "with a different experimental plan."
            )

        print("Existing experimental plan verified.")

    else:

        if DATA_FILE.exists():

            with DATA_FILE.open(
                "r",
                newline="",
                encoding="utf-8"
            ) as file:

                reader = csv.DictReader(file)

                if next(reader, None) is not None:

                    raise RuntimeError(
                        "Dataset contains records but "
                        "its experimental plan is missing."
                    )

        save_json(PLAN_FILE, manifest)

        print("Experimental plan saved.")


# ============================================================
# 11. INTERRUPTED EXPERIMENT RECOVERY
# ============================================================

def read_completed_samples(plan):

    completed = set()

    plan_by_id = {
        experiment["sample_id"]: experiment
        for experiment in plan
    }

    with DATA_FILE.open(
        "r",
        newline="",
        encoding="utf-8"
    ) as file:

        reader = csv.DictReader(file)

        for row in reader:

            if (
                None in row
                or any(
                    value is None or value == ""
                    for value in row.values()
                )
            ):

                raise ValueError(
                    "Incomplete CSV record detected."
                )

            sample_id = row["sample_id"]

            if sample_id in completed:

                raise ValueError(
                    f"Duplicate record: {sample_id}"
                )

            if sample_id not in plan_by_id:

                raise ValueError(
                    f"Unknown sample ID: {sample_id}"
                )

            experiment = plan_by_id[sample_id]

            if int(row["pair_id"]) != experiment["pair_id"]:
                raise ValueError("Pair ID mismatch.")

            if row["speed_command"] != experiment["speed_command"]:
                raise ValueError("Speed mismatch.")

            if float(row["load_kg"]) != experiment["load_kg"]:
                raise ValueError("Payload mismatch.")

            for i in range(6):

                if float(row[f"start_j{i + 1}"]) != experiment["start"][i]:
                    raise ValueError("Start joint mismatch.")

                if float(row[f"end_j{i + 1}"]) != experiment["end"][i]:
                    raise ValueError("End joint mismatch.")

            movement_time = float(
                row["movement_time_s"]
            )

            if (
                not math.isfinite(movement_time)
                or movement_time <= 0
            ):

                raise ValueError(
                    f"Invalid movement time: {sample_id}"
                )

            completed.add(sample_id)

    return completed


# ============================================================
# 12. VIRTUAL CONTROLLER VERIFICATION
# ============================================================

def verify_controller(robot):

    print_heading("VIRTUAL CONTROLLER VERIFICATION")

    print(f"Controller: {HOST}")

    info = robot.info()

    print("Controller information:")
    print(info)

    maximum_load = float(
        robot.max_load_kg()
    )

    print(
        f"API maximum payload: "
        f"{maximum_load:.4f} kg"
    )

    if maximum_load < MAX_EXPERIMENTAL_LOAD_KG:

        raise RuntimeError(
            "Configured payload exceeds API limit."
        )

    print("Payload verification: PASSED")

    print(
        "Confirm that this is your own "
        "IRB 1200 RobotStudio virtual controller."
    )

    confirmation = input(
        "Type VIRTUAL to confirm: "
    ).strip()

    if confirmation != "VIRTUAL":

        raise RuntimeError(
            "Virtual controller confirmation missing."
        )


# ============================================================
# 13. FEATURE ENGINEERING
# ============================================================

def calculate_features(robot, experiment):

    start = experiment["start"]
    end = experiment["end"]

    start_pose = robot.forward(
        start,
        tool=TOOL
    )

    end_pose = robot.forward(
        end,
        tool=TOOL
    )

    start_xyz = [
        float(value)
        for value in start_pose.position
    ]

    end_xyz = [
        float(value)
        for value in end_pose.position
    ]

    if len(start_xyz) != 3 or len(end_xyz) != 3:

        raise ValueError(
            "Invalid Cartesian coordinates."
        )

    if not all(
        math.isfinite(value)
        for value in start_xyz + end_xyz
    ):

        raise ValueError(
            "Non-finite Cartesian coordinates."
        )

    tcp_distance = math.dist(
        start_xyz,
        end_xyz
    )

    joint_displacements = [
        abs(end_angle - start_angle)
        for start_angle, end_angle in zip(
            start,
            end
        )
    ]

    return {
        "start_xyz": start_xyz,
        "end_xyz": end_xyz,
        "tcp_distance_mm": tcp_distance,
        "joint_displacements": joint_displacements,
        "total_joint_displacement_deg": sum(
            joint_displacements
        ),
        "max_joint_displacement_deg": max(
            joint_displacements
        ),
    }


# ============================================================
# 14. SIMULATED MOVEMENT TIME MEASUREMENT
# ============================================================

def measure_experiment(robot, experiment):

    features = calculate_features(
        robot,
        experiment
    )

    result = robot.move_and_time(
        experiment["start"],
        experiment["end"],
        speed=experiment["speed_command"],
        load_kg=experiment["load_kg"]
    )

    if not result.ok:

        reason = getattr(
            result,
            "reason",
            str(result)
        )

        raise RuntimeError(
            f"Simulated movement failed: {reason}"
        )

    movement_time = float(
        result.t_meas
    )

    if (
        not math.isfinite(movement_time)
        or movement_time <= 0
    ):

        raise ValueError(
            "Invalid measured movement time."
        )

    row = {
        "sample_id": experiment["sample_id"],
        "pair_id": experiment["pair_id"],
        "timestamp": timestamp(),

        "speed_command": experiment["speed_command"],
        "velocity_mm_s": experiment["velocity_mm_s"],
        "load_kg": experiment["load_kg"],

        "tcp_distance_mm": round(
            features["tcp_distance_mm"],
            6
        ),

        "total_joint_displacement_deg": round(
            features["total_joint_displacement_deg"],
            6
        ),

        "max_joint_displacement_deg": round(
            features["max_joint_displacement_deg"],
            6
        ),

        "movement_time_s": movement_time,
    }

    for i in range(6):

        row[f"start_j{i + 1}"] = experiment["start"][i]

        row[f"end_j{i + 1}"] = experiment["end"][i]

        row[f"delta_j{i + 1}"] = round(
            features["joint_displacements"][i],
            6
        )

    for i, axis in enumerate(["x", "y", "z"]):

        row[f"start_{axis}_mm"] = features["start_xyz"][i]

        row[f"end_{axis}_mm"] = features["end_xyz"][i]

    return row


# ============================================================
# 15. FAILURE LOGGING
# ============================================================

def log_failure(experiment, reason):

    row = {
        "sample_id": experiment["sample_id"],
        "pair_id": experiment["pair_id"],
        "timestamp": timestamp(),
        "speed_command": experiment["speed_command"],
        "load_kg": experiment["load_kg"],
        "reason": str(reason),
    }

    append_row(
        LOG_FILE,
        LOG_FIELDS,
        row
    )


# ============================================================
# 16. PROGRESS MONITORING
# ============================================================

def display_progress(
    completed,
    total,
    new_records,
    start_time,
    row
):

    elapsed = time.perf_counter() - start_time

    percentage = completed / total * 100

    remaining = total - completed

    average = elapsed / max(new_records, 1)

    eta = remaining * average

    filled = int(25 * completed / total)

    progress_bar = (
        "#" * filled
        + "-" * (25 - filled)
    )

    print(
        f"[{progress_bar}] "
        f"{completed}/{total} "
        f"({percentage:.1f}%) | "
        f"{row['sample_id']} | "
        f"Time: {row['movement_time_s']:.4f}s | "
        f"ETA: {format_duration(eta)}",
        flush=True
    )


# ============================================================
# 17. FINAL COLLECTION SUMMARY
# ============================================================

def save_collection_summary(
    completed,
    total,
    new_records,
    failures,
    elapsed,
    status
):

    summary = {
        "timestamp": timestamp(),
        "status": status,
        "planned_observations": total,
        "completed_observations": completed,
        "remaining_observations": total - completed,
        "new_records_this_run": new_records,
        "failures_this_run": failures,
        "completion_percentage": round(
            completed / total * 100,
            2
        ),
        "session_duration_seconds": round(
            elapsed,
            2
        ),
        "dataset_file": str(DATA_FILE),
        "failure_log": str(LOG_FILE),
    }

    save_json(
        SUMMARY_FILE,
        summary
    )

    print_heading("COLLECTION SUMMARY")

    for key, value in summary.items():

        print(
            f"{key.replace('_', ' ').title()}: "
            f"{value}"
        )


# ============================================================
# 18. AUTOMATED COLLECTION
# ============================================================

def run_collection(plan):

    completed_ids = read_completed_samples(plan)

    total = len(plan)

    completed = len(completed_ids)

    new_records = 0
    failures = 0

    status = "INCOMPLETE"

    start_time = time.perf_counter()

    print_heading("DATA COLLECTION STATUS")

    print(f"Planned observations: {total}")
    print(f"Previously completed: {completed}")
    print(f"Remaining: {total - completed}")

    if completed == total:

        print("Dataset is already complete.")

        save_collection_summary(
            completed,
            total,
            0,
            0,
            0,
            "COMPLETE"
        )

        return

    try:

        with Robot(host=HOST) as robot:

            verify_controller(robot)

            print_heading(
                "AUTOMATED SIMULATION DATA COLLECTION"
            )

            start_time = time.perf_counter()

            for experiment in plan:

                sample_id = experiment["sample_id"]

                if sample_id in completed_ids:
                    continue

                try:

                    row = measure_experiment(
                        robot,
                        experiment
                    )

                    append_row(
                        DATA_FILE,
                        DATA_FIELDS,
                        row
                    )

                except Exception as error:

                    failures += 1

                    log_failure(
                        experiment,
                        error
                    )

                    print(
                        f"\nFAILED: {sample_id}"
                    )

                    print(f"Reason: {error}")

                    # Do not continue issuing simulation
                    # commands after an unexpected failure.
                    raise

                completed_ids.add(sample_id)

                completed += 1
                new_records += 1

                display_progress(
                    completed,
                    total,
                    new_records,
                    start_time,
                    row
                )

                if completed == 20:

                    print_heading(
                        "PRELIMINARY MILESTONE: 20 RECORDS"
                    )

                    print(
                        "All 20 preliminary measurements "
                        "have been saved successfully."
                    )

                if completed == 100:

                    print_heading(
                        "PILOT MILESTONE: 100 RECORDS"
                    )

                    print(
                        "All 100 pilot measurements "
                        "have been saved successfully."
                    )

            status = "COMPLETE"

    except KeyboardInterrupt:

        status = "INTERRUPTED"

        print(
            "\nCollection interrupted by user."
        )

        print(
            "Previously saved records are preserved."
        )

        print(
            "Check the virtual controller before resuming."
        )

    except Exception as error:

        status = "STOPPED_ON_ERROR"

        print(f"\nCollection stopped: {error}")

        print(
            "Investigate the failure before restarting."
        )

        raise

    finally:

        elapsed = time.perf_counter() - start_time

        save_collection_summary(
            completed,
            total,
            new_records,
            failures,
            elapsed,
            status
        )


# ============================================================
# 19. MAIN PROGRAM
# ============================================================

def main():

    print_heading(
        "IOM600 - ROBOT MOTION TIME DATA COLLECTION"
    )

    print(f"Project root: {PROJECT_ROOT}")
    print(f"Controller: {HOST}")
    print(f"Random seed: {RANDOM_SEED}")
    print(f"Tool: {TOOL}")
    print(f"Dataset: {DATA_FILE}")

    # Prevent two collection scripts from writing
    # to the same dataset simultaneously.

    try:

        with LOCK_FILE.open(
            "x",
            encoding="utf-8"
        ) as file:

            file.write(
                f"PID: {os.getpid()}\n"
                f"Started: {timestamp()}\n"
            )

    except FileExistsError:

        raise RuntimeError(
            "Collection lock already exists. "
            "Check whether another collector is running."
        )

    try:

        print_heading("DATASET INITIALIZATION")

        initialise_dataset()

        print_heading("EXPERIMENTAL PLAN")

        pairs = generate_pairs()

        plan = build_experimental_plan(pairs)

        validate_experimental_plan(plan)

        verify_or_save_plan(plan)

        print(
            f"Dataset columns: {len(DATA_FIELDS)}"
        )

        print(
            f"Failure log columns: {len(LOG_FIELDS)}"
        )

        run_collection(plan)

    finally:

        LOCK_FILE.unlink(
            missing_ok=True
        )


# ============================================================
# MAIN EXECUTION
# ============================================================

if __name__ == "__main__":

    main()
