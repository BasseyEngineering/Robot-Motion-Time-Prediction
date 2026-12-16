
"""
IOM600 - Reachability Label Verification

Non-motion verification of the existing dataset.
No existing files are modified.
"""

import sys
from pathlib import Path
from collections import Counter

import pandas as pd

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from robot_api import Robot


# ============================================================
# CONFIGURATION
# ============================================================

HOST = "http://localhost:80"
TOOL = "bent"
RANDOM_SEED = 42

DATA_FILE = (
    Path.home()
    / "Documents"
    / "IOM600_Experimental_Data"
    / "data"
    / "raw"
    / "reachability_dataset.csv"
)

df = pd.read_csv(DATA_FILE)

print("=" * 75)
print("REACHABILITY LABEL VERIFICATION")
print("=" * 75)

print("Dataset shape:", df.shape)
print("Tool:", TOOL)
print("Robot movement commands: NONE")

confirmation = input(
    "Confirm this is your own virtual controller "
    "(type VIRTUAL): "
)

if confirmation.strip() != "VIRTUAL":
    raise SystemExit("Verification cancelled.")


# ============================================================
# CONTROLLED REFERENCE POSES
# ============================================================

reference_poses = [
    {
        "name": "Known reachable reference",
        "position": [500, 0, 400],
        "quaternion": [0, 0, 1, 0],
        "expected": True,
    },
    {
        "name": "Far outside workspace - X",
        "position": [3000, 0, 400],
        "quaternion": [0, 0, 1, 0],
        "expected": False,
    },
    {
        "name": "Far outside workspace - Y",
        "position": [0, 3000, 400],
        "quaternion": [0, 0, 1, 0],
        "expected": False,
    },
    {
        "name": "Far outside workspace - Z",
        "position": [0, 0, 3000],
        "quaternion": [0, 0, 1, 0],
        "expected": False,
    },
]

reference_matches = 0
dataset_matches = 0
reason_matches = 0
total_rechecked = 0

responses = Counter()


# ============================================================
# VERIFICATION
# ============================================================

with Robot(host=HOST) as robot:

    print("\nController information:")
    print(robot.info())

    print("\n" + "=" * 75)
    print("CONTROLLED REFERENCE TESTS")
    print("=" * 75)

    for test in reference_poses:

        result = robot.reachable(
            test["position"],
            test["quaternion"],
            tool=TOOL,
        )

        match = result.reachable == test["expected"]
        reference_matches += int(match)

        print("\nTest:", test["name"])
        print("Position:", test["position"])
        print("Expected:", test["expected"])
        print("Actual:", result.reachable)
        print("Configurations:", result.n_configs)
        print("Reason:", result.reason)
        print("Result:", "PASS" if match else "FAIL")

    print("\n" + "=" * 75)
    print("EXISTING DATASET LABEL VERIFICATION")
    print("=" * 75)

    for reason, group in df.groupby("reason"):

        sample = group.sample(
            n=min(20, len(group)),
            random_state=RANDOM_SEED,
        )

        print("\nOriginal response:", reason)

        for _, row in sample.iterrows():

            position = [
                float(row["x_mm"]),
                float(row["y_mm"]),
                float(row["z_mm"]),
            ]

            quaternion = [
                float(row["qw"]),
                float(row["qx"]),
                float(row["qy"]),
                float(row["qz"]),
            ]

            result = robot.reachable(
                position,
                quaternion,
                tool=TOOL,
            )

            label_match = (
                int(result.reachable)
                == int(row["reachable"])
            )

            reason_match = (
                result.reason == row["reason"]
            )

            dataset_matches += int(label_match)
            reason_matches += int(reason_match)
            total_rechecked += 1

            responses[result.reason] += 1

            print(
                f"{row['sample_id']} | "
                f"Expected={row['reachable']} | "
                f"Actual={int(result.reachable)} | "
                f"Configs={result.n_configs} | "
                f"Reason={result.reason} | "
                f"{'PASS' if label_match else 'FAIL'}"
            )


# ============================================================
# SUMMARY
# ============================================================

print("\n" + "=" * 75)
print("FINAL VERIFICATION SUMMARY")
print("=" * 75)

print(
    f"Reference tests passed: "
    f"{reference_matches}/{len(reference_poses)}"
)

print("Dataset observations rechecked:", total_rechecked)
print("Matching labels:", dataset_matches)
print("Matching reasons:", reason_matches)
print("Label mismatches:", total_rechecked - dataset_matches)

if total_rechecked:

    print(
        f"Label reproducibility: "
        f"{100 * dataset_matches / total_rechecked:.2f}%"
    )

print("\nController responses:")

for reason, count in responses.items():
    print(f"{reason}: {count}")

print("\nOriginal dataset modified: NO")
print("Robot movement commands issued: NO")
