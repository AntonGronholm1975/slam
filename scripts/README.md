# Scripts

- `download_dataset.sh [sequence] [destination]`: fetches a TUM RGB-D test sequence, staging
  extraction before publishing it so interrupted downloads can be retried.
- `evaluate_ate.py MAP groundtruth.txt [--fixed-scale] [--max-rmse M]`: trajectory error of a map.
  Non-finite RMSE values and non-finite thresholds are rejected.

See [mapping](../docs/mapping.md#check-accuracy).
