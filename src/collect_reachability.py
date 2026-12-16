
"""
IOM600 - PROJECT 2
ROBOT REACHABILITY CLASSIFICATION

Automated dataset collection using ABB RobotStudio.
Virtual controller only. No robot movement commands.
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
from collections import Counter


# ============================================================
# 2. PROJECT CONFIGURATION
# ============================================================

PROJECT_ROOT = Path(__file__).resolve().parents[1]

if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from robot_api import Robot


# ============================================================
# 3. EXPERIMENTAL PARAMETERS
# ============================================================

HOST = "http://localhost:80"

RANDOM_SEED = 42

N_SAMPLES = 1000

TOOL = "bent"

POSE_BOX_MM = {
    "x": [-1000, 1000],
    "y": [-1000, 1000],
    "z": [-400, 1300],
}

# Previously observed response for an unreachable pose.
# Other unknown controller responses stop collection
# rather than being incorrectly labelled unreachable.

KNOWN_UNREACHABLE_REASONS = {
    "controller error 1146",
    "a joint would pass its limit",
}


# ============================================================
# 4. LOCAL DATA STORAGE
# ============================================================

DATA_ROOT = (
    Path.home()
    / "Documents"
    / "IOM600_Experimental_Data"
)

RAW_DATA_DIR = DATA_ROOT / "data" / "raw"
LOG_DIR = DATA_ROOT / "logs"
RESULTS_DIR = DATA_ROOT / "results"

for directory in [
    RAW_DATA_DIR,
    LOG_DIR,
    RESULTS_DIR,
]:
    directory.mkdir(
        parents=True,
        exist_ok=True
    )

DATA_FILE = (
    RAW_DATA_DIR / "reachability_dataset.csv"
)

LOG_FILE = (
    LOG_DIR / "reachability_failures.csv"
)

PLAN_FILE = (
    RESULTS_DIR / "reachability_experimental_plan.json"
)

SUMMARY_FILE = (
    RESULTS_DIR / "reachability_collection_summary.json"
)

LOCK_FILE = (
    LOG_DIR / "reachability_collection.lock"
)


# ============================================================
# 5. DATASET COLUMN DEFINITIONS
# ============================================================

FEATURE_FIELDS = [
    "x_mm",
    "y_mm",
    "z_mm",
    "qw",
    "qx",
    "qy",
    "qz",
]

DATA_FIELDS = [
    "sample_id",
    "timestamp",
    *FEATURE_FIELDS,
    "tool",
    "reachable",
    "reason",
    "query_time_s",
]

LOG_FIELDS = [
    "sample_id",
    "timestamp",
    *FEATURE_FIELDS,
    "reason",
]


# ============================================================
# 6. GENERAL UTILITY FUNCTIONS
# ============================================================

def timestamp():

    return datetime.now().astimezone().isoformat()


def print_heading(title):

    print("\n" + "=" * 80)
    print(title)
    print("=" * 80)


def format_duration(seconds):

    seconds = max(0, int(seconds))

    hours, remainder = divmod(seconds, 3600)

    minutes, seconds = divmod(remainder, 60)

    return f"{hours:02d}:{minutes:02d}:{seconds:02d}"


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

    os.replace(
        temporary_file,
        file_path
    )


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

            existing_header = next(
                csv.reader(file),
                None
            )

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


# ============================================================
# 8. RANDOM QUATERNION GENERATION
# ============================================================

def generate_random_quaternion(rng):

    """
    Generate a uniformly distributed random orientation
    using a normalized four-dimensional Gaussian vector.

    ABB quaternion convention:
    [qw, qx, qy, qz]
    """

    quaternion = [
        rng.gauss(0, 1)
        for _ in range(4)
    ]

    norm = math.sqrt(
        sum(value ** 2 for value in quaternion)
    )

    if norm == 0:

        raise ValueError(
            "Zero quaternion generated."
        )

    quaternion = [
        value / norm
        for value in quaternion
    ]

    # q and -q represent the same orientation.
    # Use a consistent quaternion sign convention.

    if quaternion[0] < 0:

        quaternion = [
            -value
            for value in quaternion
        ]

    return quaternion


# ============================================================
# 9. RANDOM POSE GENERATION
# ============================================================

def generate_experimental_plan():

    rng = random.Random(RANDOM_SEED)

    plan = []

    for index in range(1, N_SAMPLES + 1):

        x = round(
            rng.uniform(*POSE_BOX_MM["x"]),
            3
        )

        y = round(
            rng.uniform(*POSE_BOX_MM["y"]),
            3
        )

        z = round(
            rng.uniform(*POSE_BOX_MM["z"]),
            3
        )

        qw, qx, qy, qz = generate_random_quaternion(
            rng
        )

        experiment = {
            "sample_id": f"R{index:05d}",
            "x_mm": x,
            "y_mm": y,
            "z_mm": z,
            "qw": qw,
            "qx": qx,
            "qy": qy,
            "qz": qz,
        }

        plan.append(experiment)

    return plan


# ============================================================
# 10. EXPERIMENTAL PLAN VALIDATION
# ============================================================

def validate_experimental_plan(plan):

    if len(plan) != N_SAMPLES:

        raise ValueError(
            "Incorrect experimental plan size."
        )

    sample_ids = {
        row["sample_id"]
        for row in plan
    }

    if len(sample_ids) != N_SAMPLES:

        raise ValueError(
            "Duplicate sample IDs."
        )

    unique_poses = {
        tuple(row[field] for field in FEATURE_FIELDS)
        for row in plan
    }

    if len(unique_poses) != N_SAMPLES:

        raise ValueError(
            "Duplicate poses detected."
        )

    for experiment in plan:

        for axis in ["x", "y", "z"]:

            value = experiment[f"{axis}_mm"]

            lower, upper = POSE_BOX_MM[axis]

            if not lower <= value <= upper:

                raise ValueError(
                    f"Invalid {axis} coordinate."
                )

        quaternion = [
            experiment[field]
            for field in ["qw", "qx", "qy", "qz"]
        ]

        if not all(
            math.isfinite(value)
            for value in quaternion
        ):

            raise ValueError(
                "Invalid quaternion values."
            )

        norm = math.sqrt(
            sum(value ** 2 for value in quaternion)
        )

        if not math.isclose(
            norm,
            1.0,
            abs_tol=1e-9
        ):

            raise ValueError(
                "Quaternion is not normalized."
            )

    if plan != generate_experimental_plan():

        raise ValueError(
            "Reproducibility verification failed."
        )

    print(f"Planned poses: {len(plan)}")
    print(f"Unique poses: {len(unique_poses)}")
    print("Quaternion normalization: PASSED")
    print("Coordinate validation: PASSED")
    print("Reproducibility: PASSED")


# ============================================================
# 11. EXPERIMENT MANIFEST
# ============================================================

def verify_or_save_plan(plan):

    manifest = {
        "random_seed": RANDOM_SEED,
        "sample_count": N_SAMPLES,
        "tool": TOOL,
        "pose_box_mm": POSE_BOX_MM,
        "orientation_sampling": "uniform_SO3",
        "quaternion_order": ["qw", "qx", "qy", "qz"],
        "dataset_columns": DATA_FIELDS,
        "unreachable_reasons": sorted(
            KNOWN_UNREACHABLE_REASONS
        ),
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
                "Experimental plan has changed."
            )

        print("Existing experimental plan verified.")

    else:

        with DATA_FILE.open(
            "r",
            newline="",
            encoding="utf-8"
        ) as file:

            if next(csv.DictReader(file), None) is not None:

                raise RuntimeError(
                    "Existing dataset has no manifest."
                )

        save_json(
            PLAN_FILE,
            manifest
        )

        print("Experimental plan saved.")


# ============================================================
# 12. INTERRUPTED COLLECTION RECOVERY
# ============================================================

def read_completed_samples(plan):

    completed = set()

    class_counts = Counter({
        0: 0,
        1: 0,
    })

    plan_by_id = {
        row["sample_id"]: row
        for row in plan
    }

    with DATA_FILE.open(
        "r",
        newline="",
        encoding="utf-8"
    ) as file:

        for row in csv.DictReader(file):

            if None in row or any(
                value is None or value == ""
                for value in row.values()
            ):

                raise ValueError(
                    "Incomplete CSV record."
                )

            sample_id = row["sample_id"]

            if sample_id in completed:

                raise ValueError(
                    f"Duplicate sample: {sample_id}"
                )

            if sample_id not in plan_by_id:

                raise ValueError(
                    f"Unknown sample: {sample_id}"
                )

            experiment = plan_by_id[sample_id]

            for field in FEATURE_FIELDS:

                if float(row[field]) != experiment[field]:

                    raise ValueError(
                        f"Pose mismatch: {sample_id}"
                    )

            if row["tool"] != TOOL:

                raise ValueError(
                    "Tool configuration mismatch."
                )

            label = int(row["reachable"])

            if label not in [0, 1]:

                raise ValueError(
                    "Invalid reachability label."
                )

            completed.add(sample_id)

            class_counts[label] += 1

    return completed, class_counts


# ============================================================
# 13. REACHABILITY RESPONSE INTERPRETATION
# ============================================================

def query_reachability(robot, position, quaternion):

    started = time.perf_counter()

    result = robot.reachable(
        position,
        quaternion,
        tool=TOOL
    )

    query_time = time.perf_counter() - started

    if not hasattr(result, "reachable"):

        raise RuntimeError(
            f"Unexpected API response: {result}"
        )

    reason = str(
        getattr(result, "reason", "")
    ).strip()

    if result.reachable is True:

        label = 1

        if not reason:
            reason = "reachable"

    elif result.reachable is False:

        if reason.lower() not in KNOWN_UNREACHABLE_REASONS:

            raise RuntimeError(
                f"Unverified unreachable response: {reason}"
            )

        label = 0

    else:

        raise RuntimeError(
            "Unexpected reachability value."
        )

    return label, reason, query_time


# ============================================================
# 14. CONTROLLER AND REFERENCE POSE VERIFICATION
# ============================================================

def verify_controller(robot):

    print_heading("VIRTUAL CONTROLLER VERIFICATION")

    print(robot.info())

    confirmation = input(
        "Confirm your own virtual controller "
        "by typing VIRTUAL: "
    ).strip()

    if confirmation != "VIRTUAL":

        raise RuntimeError(
            "Virtual controller confirmation missing."
        )

    print_heading("REFERENCE POSE VALIDATION")

    reference_tests = [
        {
            "name": "Previously reachable pose",
            "position": [500, 0, 400],
            "quaternion": [0, 0, 1, 0],
            "expected": 1,
        },
        {
            "name": "Previously unreachable pose",
            "position": [1000, 1000, 1300],
            "quaternion": [0, 0, 1, 0],
            "expected": 0,
        },
    ]

    for test in reference_tests:

        label, reason, duration = query_reachability(
            robot,
            test["position"],
            test["quaternion"]
        )

        print(f"\nReference: {test['name']}")
        print(f"Expected label: {test['expected']}")
        print(f"Actual label: {label}")
        print(f"Reason: {reason}")
        print(f"Query time: {duration:.4f}s")

        if label != test["expected"]:

            raise RuntimeError(
                "Reference pose verification failed."
            )

        print("Verification: PASSED")

    print("\nReference pose verification: SUCCESSFUL")
    print("Robot movement commands issued: NO")


# ============================================================
# 15. MEASURE ONE EXPERIMENT
# ============================================================

def measure_experiment(robot, experiment):

    position = [
        experiment["x_mm"],
        experiment["y_mm"],
        experiment["z_mm"],
    ]

    quaternion = [
        experiment["qw"],
        experiment["qx"],
        experiment["qy"],
        experiment["qz"],
    ]

    label, reason, query_time = query_reachability(
        robot,
        position,
        quaternion
    )

    row = {
        **experiment,
        "timestamp": timestamp(),
        "tool": TOOL,
        "reachable": label,
        "reason": reason,
        "query_time_s": round(query_time, 6),
    }

    return row


# ============================================================
# 16. FAILURE LOGGING
# ============================================================

def log_failure(experiment, error):

    row = {
        **experiment,
        "timestamp": timestamp(),
        "reason": str(error),
    }

    append_row(
        LOG_FILE,
        LOG_FIELDS,
        row
    )


# ============================================================
# 17. PROGRESS MONITORING
# ============================================================

def display_progress(
    completed,
    new_records,
    class_counts,
    started
):

    elapsed = time.perf_counter() - started

    percentage = completed / N_SAMPLES * 100

    average = elapsed / max(new_records, 1)

    eta = (N_SAMPLES - completed) * average

    filled = int(
        25 * completed / N_SAMPLES
    )

    progress_bar = (
        "#" * filled
        + "-" * (25 - filled)
    )

    print(
        f"[{progress_bar}] "
        f"{completed}/{N_SAMPLES} "
        f"({percentage:.1f}%) | "
        f"Reachable: {class_counts[1]} | "
        f"Unreachable: {class_counts[0]} | "
        f"ETA: {format_duration(eta)}",
        flush=True
    )


# ============================================================
# 18. FINAL COLLECTION SUMMARY
# ============================================================

def save_collection_summary(
    completed,
    class_counts,
    failures,
    new_records,
    elapsed,
    status
):

    reachable_percentage = (
        class_counts[1] / max(completed, 1) * 100
    )

    unreachable_percentage = (
        class_counts[0] / max(completed, 1) * 100
    )

    summary = {
        "timestamp": timestamp(),
        "status": status,
        "planned_observations": N_SAMPLES,
        "completed_observations": completed,
        "remaining_observations": N_SAMPLES - completed,
        "new_records_this_run": new_records,
        "failures_this_run": failures,
        "reachable_count": class_counts[1],
        "unreachable_count": class_counts[0],
        "reachable_percentage": round(
            reachable_percentage, 2
        ),
        "unreachable_percentage": round(
            unreachable_percentage, 2
        ),
        "completion_percentage": round(
            completed / N_SAMPLES * 100, 2
        ),
        "session_duration_seconds": round(
            elapsed, 2
        ),
        "dataset_file": str(DATA_FILE),
        "failure_log": str(LOG_FILE),
    }

    save_json(
        SUMMARY_FILE,
        summary
    )

    print_heading("REACHABILITY COLLECTION SUMMARY")

    for key, value in summary.items():

        print(
            f"{key.replace('_', ' ').title()}: {value}"
        )

    if completed == N_SAMPLES:

        minority_count = min(
            class_counts[0],
            class_counts[1]
        )

        if minority_count == 0:

            print(
                "\nWARNING: Only one class is present."
            )

        elif minority_count < 100:

            print(
                "\nWARNING: Minority class has fewer "
                "than 100 observations."
            )

            print(
                "Review class balance before training."
            )

    print("Robot movement commands issued: NO")


# ============================================================
# 19. AUTOMATED BULK COLLECTION
# ============================================================

def run_collection(plan):

    completed_ids, class_counts = read_completed_samples(
        plan
    )

    completed = len(completed_ids)

    new_records = 0

    failures = 0

    status = "INCOMPLETE"

    started = time.perf_counter()

    print_heading("COLLECTION STATUS")

    print(f"Planned observations: {N_SAMPLES}")
    print(f"Previously completed: {completed}")
    print(f"Remaining: {N_SAMPLES - completed}")

    if completed == N_SAMPLES:

        save_collection_summary(
            completed,
            class_counts,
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
                "AUTOMATED REACHABILITY COLLECTION"
            )

            started = time.perf_counter()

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

                    print(f"\nFAILED: {sample_id}")
                    print(f"Reason: {error}")

                    raise

                completed_ids.add(sample_id)

                completed += 1

                new_records += 1

                class_counts[row["reachable"]] += 1

                if completed % 10 == 0 or completed == 1:

                    display_progress(
                        completed,
                        new_records,
                        class_counts,
                        started
                    )

                if completed in [20, 100]:

                    print_heading(
                        f"MILESTONE: {completed} RECORDS SAVED"
                    )

            status = "COMPLETE"

    except KeyboardInterrupt:

        status = "INTERRUPTED"

        print("\nCollection interrupted.")
        print("Saved observations are preserved.")

    except Exception as error:

        status = "STOPPED_ON_ERROR"

        print(f"\nCollection stopped: {error}")

        raise

    finally:

        elapsed = time.perf_counter() - started

        save_collection_summary(
            completed,
            class_counts,
            failures,
            new_records,
            elapsed,
            status
        )


# ============================================================
# 20. MAIN PROGRAM
# ============================================================

def main():

    print_heading(
        "IOM600 - PROJECT 2 REACHABILITY CLASSIFICATION"
    )

    print(f"Project root: {PROJECT_ROOT}")
    print(f"Controller: {HOST}")
    print(f"Random seed: {RANDOM_SEED}")
    print(f"Tool: {TOOL}")
    print(f"Target observations: {N_SAMPLES}")
    print(f"Dataset: {DATA_FILE}")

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
            "Collection lock exists. "
            "Check for another running collector."
        )

    try:

        print_heading("DATASET INITIALIZATION")

        initialise_csv(
            DATA_FILE,
            DATA_FIELDS
        )

        initialise_csv(
            LOG_FILE,
            LOG_FIELDS
        )

        print_heading("EXPERIMENTAL PLAN GENERATION")

        plan = generate_experimental_plan()

        validate_experimental_plan(plan)

        verify_or_save_plan(plan)

        print(f"Dataset columns: {len(DATA_FIELDS)}")
        print(f"ML input features: {len(FEATURE_FIELDS)}")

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
