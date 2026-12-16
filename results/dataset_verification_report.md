# IOM600 Robot Machine Learning Projects
## Final Dataset Verification Report

**Status:** COMPLETED

## 1. Experimental Platform
- Robot: ABB IRB 1200-5/0.9
- Simulation software: RobotStudio 2025.5
- RobotWare: 6.16.04.00

## 2. Dataset Overview
| Parameter | Motion Time | Reachability |
|---|---:|---:|
| Original observations | 1000 | 5000 |
| Training observations | 800 | 4000 |
| Testing observations | 200 | 1000 |
| Fundamental features | 14 | 7 |
| Missing values | 0 | 0 |
| Infinite values | 0 | 0 |
| Exact duplicate rows | 0 | 0 |
| Observations removed | 0 | 0 |

## 3. Motion Time Prediction
- Machine learning task: Regression
- Target: movement_time_s
- Target unit: seconds
- Movement pairs: 50
- Velocity levels: 500, 1000, 2000, 3000 mm/s
- Payload levels: 0, 1.0625, 2.125, 3.1875, 4.25 kg
- Training movement pairs: 40
- Testing movement pairs: 10
- Movement pair overlap: 0
- Splitting method: GroupShuffleSplit

### Approved Fundamental Features
- start_j1
- start_j2
- start_j3
- start_j4
- start_j5
- start_j6
- end_j1
- end_j2
- end_j3
- end_j4
- end_j5
- end_j6
- velocity_mm_s
- load_kg

## 4. Reachability Classification
- Machine learning task: Binary classification
- Target: reachable
- Reachable: 1
- Unreachable: 0
- Splitting method: Stratified random split
- Equivalent pose overlap: 0

### Approved Input Features
- x_mm
- y_mm
- z_mm
- qw
- qx
- qy
- qz

### Class Distribution
| Class | Original | Training | Testing |
|---|---:|---:|---:|
| Unreachable | 3194 | 2555 | 639 |
| Reachable | 1806 | 1445 | 361 |
| Total | 5000 | 4000 | 1000 |

## 5. Validation Results
| Validation Stage | Passed | Total |
|---|---:|---:|
| Motion time structural validation | 15 | 15 |
| Reachability integrity validation | 17 | 17 |
| Fundamental data leakage assessment | 9 | 9 |
| Partition integrity verification | 18 | 18 |
| Saved CSV verification | 6 | 6 |
| **Total** | **65** | **65** |

## 6. Reproducibility and Data Protection
- Random state: 42
- Training fraction: 80%
- Testing fraction: 20%
- Both dataset splits are reproducible.
- Original raw datasets remain unchanged.
- All saved partition files passed SHA-256 integrity verification.
- No observations were removed.
- No missing values were imputed.
- No feature scaling has been performed.
- No machine learning models have been trained.
- Test datasets are reserved for final evaluation.

## 7. Limitations
- Data collected using a virtual robot controller.
- Motion time generalization is evaluated using held-out movement pairs within the sampled experimental conditions.
- Reachability labels represent controller-defined kinematic reachability, not collision-free trajectory feasibility.
- Additional Cartesian and engineering-derived feature provenance requires further source review.
- Dataset validation does not establish machine learning prediction accuracy.

## 8. Conclusion
Both datasets have passed the implemented integrity, fundamental feature, leakage, partition and file verification checks.

The validated training partitions are ready for exploratory data analysis and subsequent machine learning development.

## 9. Next Stage
Notebook 02: Exploratory Data Analysis.

Only the training datasets will be used for exploratory analysis and model development.
