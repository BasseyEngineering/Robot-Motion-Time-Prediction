
"""
IOM600 - PROJECT 2 DATASET EXTENSION

Extend the existing reachability dataset
from 1,000 to 5,000 observations.

Preserve all existing observations and poses.
"""

import csv
import json
import hashlib
import shutil

from datetime import datetime

import collect_reachability as collector


# ============================================================
# CONFIGURATION
# ============================================================

ORIGINAL_SAMPLES = 1000
TARGET_SAMPLES = 5000

DATA_FILE = collector.DATA_FILE
PLAN_FILE = collector.PLAN_FILE
SUMMARY_FILE = collector.SUMMARY_FILE
LOG_FILE = collector.LOG_FILE


# ============================================================
# UTILITY FUNCTIONS
# ============================================================

def heading(title):

    print("\n" + "=" * 80)
    print(title)
    print("=" * 80)


def calculate_hash(file_path):

    return hashlib.sha256(
        file_path.read_bytes()
    ).hexdigest()


# ============================================================
# DATASET EXTENSION
# ============================================================

def extend_dataset():

    heading("PROJECT 2 - DATASET EXTENSION")

    print(f"Original target: {ORIGINAL_SAMPLES}")
    print(f"New target: {TARGET_SAMPLES}")
    print(f"Dataset: {DATA_FILE}")

    # Prevent modification during active collection.

    if collector.LOCK_FILE.exists():

        raise RuntimeError(
            "Collection lock exists. "
            "Check that no collector is running."
        )

    # Verify existing files.

    for file_path in [
        DATA_FILE,
        PLAN_FILE,
        SUMMARY_FILE,
        LOG_FILE,
    ]:

        if not file_path.exists():

            raise FileNotFoundError(file_path)

    original_hash = calculate_hash(DATA_FILE)

    with PLAN_FILE.open(
        "r",
        encoding="utf-8"
    ) as file:

        manifest = json.load(file)

    current_target = manifest["sample_count"]

    if current_target not in [
        ORIGINAL_SAMPLES,
        TARGET_SAMPLES,
    ]:

        raise RuntimeError(
            f"Unexpected target: {current_target}"
        )

    # ========================================================
    # VERIFY EXISTING EXPERIMENTAL CONFIGURATION
    # ========================================================

    heading("EXISTING EXPERIMENT VERIFICATION")

    collector.N_SAMPLES = current_target

    current_plan = collector.generate_experimental_plan()

    collector.validate_experimental_plan(
        current_plan
    )

    collector.verify_or_save_plan(
        current_plan
    )

    completed_ids, class_counts = (
        collector.read_completed_samples(
            current_plan
        )
    )

    completed = len(completed_ids)

    print(f"Existing observations: {completed}")
    print(f"Reachable: {class_counts[1]}")
    print(f"Unreachable: {class_counts[0]}")

    if completed < ORIGINAL_SAMPLES:

        raise RuntimeError(
            "Original dataset is incomplete."
        )

    # ========================================================
    # GENERATE EXTENDED EXPERIMENTAL PLAN
    # ========================================================

    heading("EXTENDED EXPERIMENTAL PLAN")

    collector.N_SAMPLES = TARGET_SAMPLES

    extended_plan = (
        collector.generate_experimental_plan()
    )

    collector.validate_experimental_plan(
        extended_plan
    )

    # Ensure every previously planned pose is unchanged.

    if extended_plan[:current_target] != current_plan:

        raise RuntimeError(
            "Existing experimental poses have changed."
        )

    print("Existing poses preserved: PASSED")
    print("Extended plan validation: PASSED")
    print(f"Final planned poses: {len(extended_plan)}")
    print(f"Remaining observations: {TARGET_SAMPLES-completed}")

    # ========================================================
    # BACKUP ORIGINAL EXPERIMENT LOCALLY
    # ========================================================

    if current_target == ORIGINAL_SAMPLES:

        heading("LOCAL BACKUP OF ORIGINAL DATASET")

        backup_timestamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S"
        )

        backup_dir = (
            collector.DATA_ROOT
            / "backups"
            / f"reachability_1000_{backup_timestamp}"
        )

        backup_dir.mkdir(
            parents=True,
            exist_ok=False
        )

        for source in [
            DATA_FILE,
            PLAN_FILE,
            SUMMARY_FILE,
            LOG_FILE,
        ]:

            destination = backup_dir / source.name

            shutil.copy2(
                source,
                destination
            )

            if calculate_hash(source) != calculate_hash(
                destination
            ):

                raise RuntimeError(
                    f"Backup verification failed: {source}"
                )

            print(f"Backup verified: {source.name}")

        print(f"Backup directory: {backup_dir}")

        # ====================================================
        # UPDATE EXPERIMENTAL MANIFEST
        # ====================================================

        heading("UPDATE EXPERIMENTAL MANIFEST")

        manifest["sample_count"] = TARGET_SAMPLES

        manifest["experiments"] = extended_plan

        collector.save_json(
            PLAN_FILE,
            manifest
        )

        print("Experimental manifest updated.")

    else:

        print(
            "Extended manifest already exists. "
            "Resuming previous extension."
        )

    # Verify original dataset has not been modified.

    if calculate_hash(DATA_FILE) != original_hash:

        raise RuntimeError(
            "Existing dataset was unexpectedly modified."
        )

    print("Existing dataset integrity: PASSED")

    collector.verify_or_save_plan(
        extended_plan
    )

    heading("EXTENSION PREPARATION COMPLETE")

    print(f"Preserved observations: {completed}")
    print(f"Final target: {TARGET_SAMPLES}")
    print(f"Remaining: {TARGET_SAMPLES-completed}")

    # ========================================================
    # START AUTOMATED COLLECTION
    # ========================================================

    collector.main()


if __name__ == "__main__":

    extend_dataset()
