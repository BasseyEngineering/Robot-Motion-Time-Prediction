# IOM600 Robot Machine Learning Projects

## Final Technical Evaluation Summary

Robot: ABB IRB 1200-5/0.9
Simulation environment: ABB RobotStudio 2025.5

## Dataset allocation

| Project | Total | Training | Independent test |
|---|---:|---:|---:|
| Movement time prediction | 1000 | 800 | 200 |
| Reachability classification | 5000 | 4000 | 1000 |
| Total | 6000 | 4800 | 1200 |

Both projects reserved 20% of their data for independent testing.

## Project 1: Movement Time Prediction

Final model: Random Forest Regressor
Input configuration: 12 engineered features
Validation: 5-fold GroupKFold

| Metric | Baseline test | Optimized test |
|---|---:|---:|
| MAE (s) | 0.489698 | 0.060481 |
| RMSE (s) | 0.661308 | 0.079761 |
| R2 | -0.001576 | 0.985430 |

- MAE reduction: 87.65%
- RMSE reduction: 87.94%
- Prediction bias: 0.013008 s
- MAPE: 7.37%
- Independent movement groups evaluated: 10

## Project 2: Reachability Classification

Final model: Random Forest Classifier
Input configuration: 7 position and orientation features
Validation: 5-fold StratifiedKFold
Classification threshold: 0.50
Decision rule: Reachable if probability > 0.50

| Metric | Baseline test | Optimized test |
|---|---:|---:|
| Accuracy | 0.639000 | 0.825000 |
| Balanced Accuracy | 0.500000 | 0.819080 |
| Precision | 0.000000 | 0.738462 |
| Recall | 0.000000 | 0.797784 |
| F1 | 0.000000 | 0.766977 |
| ROC-AUC | 0.500000 | 0.897394 |

### Confusion matrix

| Outcome | Count |
|---|---:|
| TN | 537 |
| FP | 102 |
| FN | 73 |
| TP | 288 |

- Classification error reduction: 51.52%
- False positive rate: 15.96%

## Project limitations

- Both datasets were collected using an ABB IRB 1200 virtual robot in RobotStudio. Performance on a physical robot has not been independently verified.
- The movement time model was evaluated on ten previously unseen movement groups within the sampled operating conditions.
- Regression test performance was substantially better than mean cross-validation performance. This may reflect differences in movement group difficulty and does not guarantee equally low errors on all future datasets.
- The reachability dataset is class imbalanced. Balanced accuracy is therefore used as the primary classification metric.
- The reachability classifier produced false positive and false negative predictions.
- Reachability labels represent controller-defined kinematic reachability, not verified collision-free trajectory feasibility.
- The reachability model must not replace robot controller verification or industrial safety systems.
- Generalization to different robot models, tools, payload ranges and operating environments has not been established.
- Cross-validation metrics are mean fold scores, whereas independent test metrics are calculated over the complete reserved test datasets.
- Model and hyperparameter selection used cross-validation results, which may introduce selection optimism in the reported validation scores.

## Conclusion

Both machine learning projects successfully outperformed their respective baseline models on independent test datasets.

The movement time prediction model demonstrated strong predictive performance for previously unseen movement groups within the sampled simulation conditions.

The reachability classifier demonstrated meaningful predictive capability, although false positive and false negative predictions remain.

The classifier is a preliminary predictive tool and must not replace robot controller verification or industrial safety systems.

No additional training, feature selection, hyperparameter optimization or threshold adjustment was performed using the independent test datasets.

Technical evaluation status: COMPLETED.
