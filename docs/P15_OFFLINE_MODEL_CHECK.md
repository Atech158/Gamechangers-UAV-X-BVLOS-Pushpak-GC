# P1.5 offline model check

Dataset only; 39 validation images and 101 selected training export images, evaluated 2026-11-28 with M001. Raw predictions: `/home/azureuser/grokbot_runs/pipeline/p15_offline_full.json`. Inference uses the Ultralytics default maximum detections per image; tile-edge partial objects and annotations can also affect the false-positive count. Matched-score distributions below use the best matching prediction independently per ground-truth instance, while the precision/recall tables use one-to-one matching. IoU ≥ 0.3, confidence-ordered one-to-one matching within each image and class. Tiled predictions are combined without cross-tile NMS; duplicate tile detections count as false positives. Training exports may overlap; train counts are export-image counts, not independent samples.

## 640, full frame

| Split | Class | Ground truth | Threshold | TP | FP | Recall | Precision |
|---|---|---:|---:|---:|---:|---:|---:|
| val | survivor | 5 | 0.25 | 5 | 3 | 1.000 | 0.625 |
| val | survivor | 5 | 0.10 | 5 | 7 | 1.000 | 0.417 |
| val | survivor | 5 | 0.05 | 5 | 7 | 1.000 | 0.417 |
| val | survivor | 5 | 0.01 | 5 | 14 | 1.000 | 0.263 |
| val | wreckage | 14 | 0.25 | 11 | 1 | 0.786 | 0.917 |
| val | wreckage | 14 | 0.10 | 13 | 5 | 0.929 | 0.722 |
| val | wreckage | 14 | 0.05 | 14 | 8 | 1.000 | 0.636 |
| val | wreckage | 14 | 0.01 | 14 | 31 | 1.000 | 0.311 |
| val | tent | 11 | 0.25 | 11 | 1 | 1.000 | 0.917 |
| val | tent | 11 | 0.10 | 11 | 3 | 1.000 | 0.786 |
| val | tent | 11 | 0.05 | 11 | 10 | 1.000 | 0.524 |
| val | tent | 11 | 0.01 | 11 | 16 | 1.000 | 0.407 |
| val | supply_crate | 8 | 0.25 | 7 | 0 | 0.875 | 1.000 |
| val | supply_crate | 8 | 0.10 | 7 | 0 | 0.875 | 1.000 |
| val | supply_crate | 8 | 0.05 | 7 | 0 | 0.875 | 1.000 |
| val | supply_crate | 8 | 0.01 | 7 | 4 | 0.875 | 0.636 |
| val | signal_fire | 9 | 0.25 | 9 | 0 | 1.000 | 1.000 |
| val | signal_fire | 9 | 0.10 | 9 | 1 | 1.000 | 0.900 |
| val | signal_fire | 9 | 0.05 | 9 | 1 | 1.000 | 0.900 |
| val | signal_fire | 9 | 0.01 | 9 | 4 | 1.000 | 0.692 |
| train | survivor | 16 | 0.25 | 9 | 0 | 0.562 | 1.000 |
| train | survivor | 16 | 0.10 | 15 | 3 | 0.938 | 0.833 |
| train | survivor | 16 | 0.05 | 15 | 10 | 0.938 | 0.600 |
| train | survivor | 16 | 0.01 | 16 | 26 | 1.000 | 0.381 |
| train | wreckage | 65 | 0.25 | 60 | 7 | 0.923 | 0.896 |
| train | wreckage | 65 | 0.10 | 62 | 15 | 0.954 | 0.805 |
| train | wreckage | 65 | 0.05 | 63 | 29 | 0.969 | 0.685 |
| train | wreckage | 65 | 0.01 | 64 | 106 | 0.985 | 0.376 |
| train | tent | 45 | 0.25 | 43 | 0 | 0.956 | 1.000 |
| train | tent | 45 | 0.10 | 45 | 7 | 1.000 | 0.865 |
| train | tent | 45 | 0.05 | 45 | 14 | 1.000 | 0.763 |
| train | tent | 45 | 0.01 | 45 | 41 | 1.000 | 0.523 |
| train | supply_crate | 9 | 0.25 | 6 | 3 | 0.667 | 0.667 |
| train | supply_crate | 9 | 0.10 | 6 | 5 | 0.667 | 0.545 |
| train | supply_crate | 9 | 0.05 | 6 | 8 | 0.667 | 0.429 |
| train | supply_crate | 9 | 0.01 | 6 | 18 | 0.667 | 0.250 |
| train | signal_fire | 16 | 0.25 | 16 | 15 | 1.000 | 0.516 |
| train | signal_fire | 16 | 0.10 | 16 | 16 | 1.000 | 0.500 |
| train | signal_fire | 16 | 0.05 | 16 | 26 | 1.000 | 0.381 |
| train | signal_fire | 16 | 0.01 | 16 | 49 | 1.000 | 0.246 |

Matched ground-truth score distributions (best same-class IoU ≥ 0.3, 0 if none):

| Split | Class | Group | n | Min | Median | Max |
|---|---|---|---:|---:|---:|---:|
| train | survivor | 20–25 m | 1 | 0.035 | 0.035 | 0.035 |
| train | survivor | 25–35 m | 9 | 0.348 | 0.511 | 0.783 |
| train | survivor | <20 px | 16 | 0.035 | 0.409 | 0.783 |
| train | survivor | all | 16 | 0.035 | 0.409 | 0.783 |
| train | survivor | altitude other/unknown | 6 | 0.104 | 0.106 | 0.109 |
| train | survivor | nadir | 7 | 0.470 | 0.746 | 0.783 |
| train | survivor | oblique | 9 | 0.035 | 0.109 | 0.511 |
| train | wreckage | 15–20 m | 7 | 0.599 | 0.956 | 0.967 |
| train | wreckage | 20–25 m | 5 | 0.273 | 0.922 | 0.922 |
| train | wreckage | 20–50 px | 22 | 0.830 | 0.861 | 0.950 |
| train | wreckage | 25–35 m | 31 | 0.030 | 0.843 | 0.966 |
| train | wreckage | <20 px | 24 | 0.000 | 0.512 | 0.712 |
| train | wreckage | all | 65 | 0.000 | 0.843 | 0.977 |
| train | wreckage | altitude other/unknown | 22 | 0.000 | 0.891 | 0.977 |
| train | wreckage | nadir | 17 | 0.839 | 0.932 | 0.967 |
| train | wreckage | oblique | 48 | 0.000 | 0.771 | 0.977 |
| train | wreckage | ≥50 px | 19 | 0.922 | 0.966 | 0.977 |
| train | tent | 15–20 m | 3 | 0.915 | 0.915 | 0.915 |
| train | tent | 20–25 m | 10 | 0.918 | 0.926 | 0.953 |
| train | tent | 20–50 px | 23 | 0.852 | 0.919 | 0.953 |
| train | tent | 25–35 m | 17 | 0.108 | 0.892 | 0.938 |
| train | tent | <20 px | 7 | 0.108 | 0.698 | 0.943 |
| train | tent | all | 45 | 0.108 | 0.922 | 0.961 |
| train | tent | altitude other/unknown | 15 | 0.922 | 0.947 | 0.961 |
| train | tent | nadir | 18 | 0.892 | 0.919 | 0.951 |
| train | tent | oblique | 27 | 0.108 | 0.938 | 0.961 |
| train | tent | ≥50 px | 15 | 0.855 | 0.947 | 0.961 |
| train | supply_crate | 15–20 m | 3 | 0.000 | 0.880 | 0.880 |
| train | supply_crate | 20–25 m | 1 | 0.932 | 0.932 | 0.932 |
| train | supply_crate | 20–50 px | 2 | 0.880 | 0.880 | 0.880 |
| train | supply_crate | 25–35 m | 2 | 0.509 | 0.653 | 0.797 |
| train | supply_crate | <20 px | 6 | 0.000 | 0.533 | 0.932 |
| train | supply_crate | all | 9 | 0.000 | 0.557 | 0.932 |
| train | supply_crate | altitude other/unknown | 3 | 0.000 | 0.000 | 0.557 |
| train | supply_crate | oblique | 9 | 0.000 | 0.557 | 0.932 |
| train | supply_crate | ≥50 px | 1 | 0.000 | 0.000 | 0.000 |
| train | signal_fire | 20–25 m | 4 | 0.615 | 0.615 | 0.724 |
| train | signal_fire | 20–50 px | 6 | 0.813 | 0.841 | 0.925 |
| train | signal_fire | 25–35 m | 12 | 0.372 | 0.743 | 0.925 |
| train | signal_fire | <20 px | 10 | 0.372 | 0.627 | 0.724 |
| train | signal_fire | all | 16 | 0.372 | 0.658 | 0.925 |
| train | signal_fire | oblique | 16 | 0.372 | 0.658 | 0.925 |
| val | survivor | 20–25 m | 1 | 0.752 | 0.752 | 0.752 |
| val | survivor | 25–35 m | 4 | 0.664 | 0.788 | 0.869 |
| val | survivor | <20 px | 5 | 0.664 | 0.770 | 0.869 |
| val | survivor | all | 5 | 0.664 | 0.770 | 0.869 |
| val | survivor | nadir | 2 | 0.770 | 0.819 | 0.869 |
| val | survivor | oblique | 3 | 0.664 | 0.752 | 0.805 |
| val | wreckage | 15–20 m | 2 | 0.843 | 0.888 | 0.932 |
| val | wreckage | 20–25 m | 2 | 0.260 | 0.622 | 0.983 |
| val | wreckage | 20–50 px | 6 | 0.661 | 0.830 | 0.983 |
| val | wreckage | 25–35 m | 10 | 0.084 | 0.743 | 0.961 |
| val | wreckage | <20 px | 4 | 0.084 | 0.180 | 0.260 |
| val | wreckage | all | 14 | 0.084 | 0.795 | 0.983 |
| val | wreckage | nadir | 3 | 0.740 | 0.924 | 0.932 |
| val | wreckage | oblique | 11 | 0.084 | 0.746 | 0.983 |
| val | wreckage | ≥50 px | 4 | 0.843 | 0.925 | 0.961 |
| val | tent | 15–20 m | 1 | 0.890 | 0.890 | 0.890 |
| val | tent | 20–25 m | 1 | 0.663 | 0.663 | 0.663 |
| val | tent | 20–50 px | 8 | 0.663 | 0.899 | 0.961 |
| val | tent | 25–35 m | 9 | 0.304 | 0.890 | 0.961 |
| val | tent | <20 px | 3 | 0.304 | 0.497 | 0.807 |
| val | tent | all | 11 | 0.304 | 0.890 | 0.961 |
| val | tent | nadir | 3 | 0.863 | 0.923 | 0.935 |
| val | tent | oblique | 8 | 0.304 | 0.848 | 0.961 |
| val | supply_crate | 15–20 m | 1 | 0.938 | 0.938 | 0.938 |
| val | supply_crate | 20–25 m | 3 | 0.708 | 0.746 | 0.933 |
| val | supply_crate | 20–50 px | 2 | 0.708 | 0.823 | 0.938 |
| val | supply_crate | 25–35 m | 4 | 0.000 | 0.698 | 0.949 |
| val | supply_crate | <20 px | 6 | 0.000 | 0.752 | 0.949 |
| val | supply_crate | all | 8 | 0.000 | 0.752 | 0.949 |
| val | supply_crate | nadir | 1 | 0.758 | 0.758 | 0.758 |
| val | supply_crate | oblique | 7 | 0.000 | 0.746 | 0.949 |
| val | signal_fire | 15–20 m | 2 | 0.951 | 0.955 | 0.960 |
| val | signal_fire | 20–25 m | 1 | 0.919 | 0.919 | 0.919 |
| val | signal_fire | 20–50 px | 6 | 0.561 | 0.862 | 0.951 |
| val | signal_fire | 25–35 m | 5 | 0.325 | 0.577 | 0.864 |
| val | signal_fire | <20 px | 2 | 0.325 | 0.451 | 0.577 |
| val | signal_fire | all | 9 | 0.325 | 0.860 | 0.960 |
| val | signal_fire | altitude other/unknown | 1 | 0.860 | 0.860 | 0.860 |
| val | signal_fire | nadir | 3 | 0.561 | 0.860 | 0.864 |
| val | signal_fire | oblique | 6 | 0.325 | 0.844 | 0.960 |
| val | signal_fire | ≥50 px | 1 | 0.960 | 0.960 | 0.960 |

## 640, 2×2 tiles

| Split | Class | Ground truth | Threshold | TP | FP | Recall | Precision |
|---|---|---:|---:|---:|---:|---:|---:|
| val | survivor | 5 | 0.25 | 5 | 9 | 1.000 | 0.357 |
| val | survivor | 5 | 0.10 | 5 | 21 | 1.000 | 0.192 |
| val | survivor | 5 | 0.05 | 5 | 32 | 1.000 | 0.135 |
| val | survivor | 5 | 0.01 | 5 | 56 | 1.000 | 0.082 |
| val | wreckage | 14 | 0.25 | 13 | 12 | 0.929 | 0.520 |
| val | wreckage | 14 | 0.10 | 14 | 18 | 1.000 | 0.438 |
| val | wreckage | 14 | 0.05 | 14 | 31 | 1.000 | 0.311 |
| val | wreckage | 14 | 0.01 | 14 | 70 | 1.000 | 0.167 |
| val | tent | 11 | 0.25 | 10 | 1 | 0.909 | 0.909 |
| val | tent | 11 | 0.10 | 11 | 3 | 1.000 | 0.786 |
| val | tent | 11 | 0.05 | 11 | 5 | 1.000 | 0.688 |
| val | tent | 11 | 0.01 | 11 | 10 | 1.000 | 0.524 |
| val | supply_crate | 8 | 0.25 | 8 | 2 | 1.000 | 0.800 |
| val | supply_crate | 8 | 0.10 | 8 | 3 | 1.000 | 0.727 |
| val | supply_crate | 8 | 0.05 | 8 | 3 | 1.000 | 0.727 |
| val | supply_crate | 8 | 0.01 | 8 | 8 | 1.000 | 0.500 |
| val | signal_fire | 9 | 0.25 | 9 | 2 | 1.000 | 0.818 |
| val | signal_fire | 9 | 0.10 | 9 | 4 | 1.000 | 0.692 |
| val | signal_fire | 9 | 0.05 | 9 | 5 | 1.000 | 0.643 |
| val | signal_fire | 9 | 0.01 | 9 | 8 | 1.000 | 0.529 |
| train | survivor | 16 | 0.25 | 15 | 6 | 0.938 | 0.714 |
| train | survivor | 16 | 0.10 | 16 | 28 | 1.000 | 0.364 |
| train | survivor | 16 | 0.05 | 16 | 38 | 1.000 | 0.296 |
| train | survivor | 16 | 0.01 | 16 | 123 | 1.000 | 0.115 |
| train | wreckage | 65 | 0.25 | 60 | 70 | 0.923 | 0.462 |
| train | wreckage | 65 | 0.10 | 61 | 124 | 0.938 | 0.330 |
| train | wreckage | 65 | 0.05 | 61 | 158 | 0.938 | 0.279 |
| train | wreckage | 65 | 0.01 | 61 | 284 | 0.938 | 0.177 |
| train | tent | 45 | 0.25 | 39 | 46 | 0.867 | 0.459 |
| train | tent | 45 | 0.10 | 39 | 71 | 0.867 | 0.355 |
| train | tent | 45 | 0.05 | 39 | 93 | 0.867 | 0.295 |
| train | tent | 45 | 0.01 | 39 | 139 | 0.867 | 0.219 |
| train | supply_crate | 9 | 0.25 | 7 | 8 | 0.778 | 0.467 |
| train | supply_crate | 9 | 0.10 | 7 | 14 | 0.778 | 0.333 |
| train | supply_crate | 9 | 0.05 | 7 | 14 | 0.778 | 0.333 |
| train | supply_crate | 9 | 0.01 | 7 | 18 | 0.778 | 0.280 |
| train | signal_fire | 16 | 0.25 | 13 | 21 | 0.812 | 0.382 |
| train | signal_fire | 16 | 0.10 | 13 | 28 | 0.812 | 0.317 |
| train | signal_fire | 16 | 0.05 | 13 | 36 | 0.812 | 0.265 |
| train | signal_fire | 16 | 0.01 | 13 | 66 | 0.812 | 0.165 |

Matched ground-truth score distributions (best same-class IoU ≥ 0.3, 0 if none):

| Split | Class | Group | n | Min | Median | Max |
|---|---|---|---:|---:|---:|---:|
| train | survivor | 20–25 m | 1 | 0.423 | 0.423 | 0.423 |
| train | survivor | 25–35 m | 9 | 0.164 | 0.736 | 0.891 |
| train | survivor | <20 px | 16 | 0.164 | 0.717 | 0.891 |
| train | survivor | all | 16 | 0.164 | 0.717 | 0.891 |
| train | survivor | altitude other/unknown | 6 | 0.699 | 0.792 | 0.885 |
| train | survivor | nadir | 7 | 0.483 | 0.736 | 0.855 |
| train | survivor | oblique | 9 | 0.164 | 0.699 | 0.891 |
| train | wreckage | 15–20 m | 7 | 0.496 | 0.908 | 0.922 |
| train | wreckage | 20–25 m | 5 | 0.583 | 0.591 | 0.751 |
| train | wreckage | 20–50 px | 22 | 0.759 | 0.923 | 0.984 |
| train | wreckage | 25–35 m | 31 | 0.160 | 0.891 | 0.984 |
| train | wreckage | <20 px | 24 | 0.000 | 0.703 | 0.891 |
| train | wreckage | all | 65 | 0.000 | 0.826 | 0.984 |
| train | wreckage | altitude other/unknown | 22 | 0.000 | 0.570 | 0.923 |
| train | wreckage | nadir | 17 | 0.570 | 0.923 | 0.984 |
| train | wreckage | oblique | 48 | 0.000 | 0.756 | 0.966 |
| train | wreckage | ≥50 px | 19 | 0.000 | 0.591 | 0.966 |
| train | tent | 15–20 m | 3 | 0.908 | 0.908 | 0.908 |
| train | tent | 20–25 m | 10 | 0.000 | 0.924 | 0.969 |
| train | tent | 20–50 px | 23 | 0.000 | 0.924 | 0.969 |
| train | tent | 25–35 m | 17 | 0.349 | 0.917 | 0.964 |
| train | tent | <20 px | 7 | 0.349 | 0.886 | 0.895 |
| train | tent | all | 45 | 0.000 | 0.903 | 0.969 |
| train | tent | altitude other/unknown | 15 | 0.000 | 0.895 | 0.950 |
| train | tent | nadir | 18 | 0.000 | 0.916 | 0.964 |
| train | tent | oblique | 27 | 0.000 | 0.895 | 0.969 |
| train | tent | ≥50 px | 15 | 0.000 | 0.814 | 0.950 |
| train | supply_crate | 15–20 m | 3 | 0.000 | 0.939 | 0.939 |
| train | supply_crate | 20–25 m | 1 | 0.961 | 0.961 | 0.961 |
| train | supply_crate | 20–50 px | 2 | 0.939 | 0.939 | 0.939 |
| train | supply_crate | 25–35 m | 2 | 0.440 | 0.618 | 0.797 |
| train | supply_crate | <20 px | 6 | 0.000 | 0.447 | 0.961 |
| train | supply_crate | all | 9 | 0.000 | 0.447 | 0.961 |
| train | supply_crate | altitude other/unknown | 3 | 0.000 | 0.447 | 0.447 |
| train | supply_crate | oblique | 9 | 0.000 | 0.447 | 0.961 |
| train | supply_crate | ≥50 px | 1 | 0.000 | 0.000 | 0.000 |
| train | signal_fire | 20–25 m | 4 | 0.006 | 0.006 | 0.865 |
| train | signal_fire | 20–50 px | 6 | 0.691 | 0.772 | 0.921 |
| train | signal_fire | 25–35 m | 12 | 0.390 | 0.820 | 0.921 |
| train | signal_fire | <20 px | 10 | 0.006 | 0.782 | 0.865 |
| train | signal_fire | all | 16 | 0.006 | 0.782 | 0.921 |
| train | signal_fire | oblique | 16 | 0.006 | 0.782 | 0.921 |
| val | survivor | 20–25 m | 1 | 0.789 | 0.789 | 0.789 |
| val | survivor | 25–35 m | 4 | 0.629 | 0.744 | 0.851 |
| val | survivor | <20 px | 5 | 0.629 | 0.774 | 0.851 |
| val | survivor | all | 5 | 0.629 | 0.774 | 0.851 |
| val | survivor | nadir | 2 | 0.629 | 0.740 | 0.851 |
| val | survivor | oblique | 3 | 0.713 | 0.774 | 0.789 |
| val | wreckage | 15–20 m | 2 | 0.728 | 0.833 | 0.937 |
| val | wreckage | 20–25 m | 2 | 0.710 | 0.840 | 0.969 |
| val | wreckage | 20–50 px | 6 | 0.713 | 0.897 | 0.969 |
| val | wreckage | 25–35 m | 10 | 0.224 | 0.793 | 0.967 |
| val | wreckage | <20 px | 4 | 0.224 | 0.439 | 0.710 |
| val | wreckage | all | 14 | 0.224 | 0.793 | 0.969 |
| val | wreckage | nadir | 3 | 0.728 | 0.951 | 0.967 |
| val | wreckage | oblique | 11 | 0.224 | 0.765 | 0.969 |
| val | wreckage | ≥50 px | 4 | 0.728 | 0.830 | 0.937 |
| val | tent | 15–20 m | 1 | 0.938 | 0.938 | 0.938 |
| val | tent | 20–25 m | 1 | 0.785 | 0.785 | 0.785 |
| val | tent | 20–50 px | 8 | 0.785 | 0.934 | 0.963 |
| val | tent | 25–35 m | 9 | 0.233 | 0.926 | 0.963 |
| val | tent | <20 px | 3 | 0.233 | 0.510 | 0.660 |
| val | tent | all | 11 | 0.233 | 0.926 | 0.963 |
| val | tent | nadir | 3 | 0.930 | 0.941 | 0.963 |
| val | tent | oblique | 8 | 0.233 | 0.837 | 0.959 |
| val | supply_crate | 15–20 m | 1 | 0.618 | 0.618 | 0.618 |
| val | supply_crate | 20–25 m | 3 | 0.692 | 0.707 | 0.910 |
| val | supply_crate | 20–50 px | 2 | 0.618 | 0.764 | 0.910 |
| val | supply_crate | 25–35 m | 4 | 0.878 | 0.894 | 0.957 |
| val | supply_crate | <20 px | 6 | 0.692 | 0.880 | 0.957 |
| val | supply_crate | all | 8 | 0.618 | 0.880 | 0.957 |
| val | supply_crate | nadir | 1 | 0.906 | 0.906 | 0.906 |
| val | supply_crate | oblique | 7 | 0.618 | 0.878 | 0.957 |
| val | signal_fire | 15–20 m | 2 | 0.727 | 0.800 | 0.873 |
| val | signal_fire | 20–25 m | 1 | 0.950 | 0.950 | 0.950 |
| val | signal_fire | 20–50 px | 6 | 0.733 | 0.900 | 0.950 |
| val | signal_fire | 25–35 m | 5 | 0.668 | 0.776 | 0.926 |
| val | signal_fire | <20 px | 2 | 0.668 | 0.761 | 0.853 |
| val | signal_fire | all | 9 | 0.668 | 0.853 | 0.950 |
| val | signal_fire | altitude other/unknown | 1 | 0.946 | 0.946 | 0.946 |
| val | signal_fire | nadir | 3 | 0.776 | 0.926 | 0.946 |
| val | signal_fire | oblique | 6 | 0.668 | 0.793 | 0.950 |
| val | signal_fire | ≥50 px | 1 | 0.727 | 0.727 | 0.727 |

## 960, full frame

| Split | Class | Ground truth | Threshold | TP | FP | Recall | Precision |
|---|---|---:|---:|---:|---:|---:|---:|
| val | survivor | 5 | 0.25 | 5 | 4 | 1.000 | 0.556 |
| val | survivor | 5 | 0.10 | 5 | 6 | 1.000 | 0.455 |
| val | survivor | 5 | 0.05 | 5 | 9 | 1.000 | 0.357 |
| val | survivor | 5 | 0.01 | 5 | 25 | 1.000 | 0.167 |
| val | wreckage | 14 | 0.25 | 14 | 3 | 1.000 | 0.824 |
| val | wreckage | 14 | 0.10 | 14 | 6 | 1.000 | 0.700 |
| val | wreckage | 14 | 0.05 | 14 | 12 | 1.000 | 0.538 |
| val | wreckage | 14 | 0.01 | 14 | 33 | 1.000 | 0.298 |
| val | tent | 11 | 0.25 | 11 | 2 | 1.000 | 0.846 |
| val | tent | 11 | 0.10 | 11 | 3 | 1.000 | 0.786 |
| val | tent | 11 | 0.05 | 11 | 4 | 1.000 | 0.733 |
| val | tent | 11 | 0.01 | 11 | 10 | 1.000 | 0.524 |
| val | supply_crate | 8 | 0.25 | 8 | 0 | 1.000 | 1.000 |
| val | supply_crate | 8 | 0.10 | 8 | 1 | 1.000 | 0.889 |
| val | supply_crate | 8 | 0.05 | 8 | 2 | 1.000 | 0.800 |
| val | supply_crate | 8 | 0.01 | 8 | 2 | 1.000 | 0.800 |
| val | signal_fire | 9 | 0.25 | 9 | 0 | 1.000 | 1.000 |
| val | signal_fire | 9 | 0.10 | 9 | 0 | 1.000 | 1.000 |
| val | signal_fire | 9 | 0.05 | 9 | 0 | 1.000 | 1.000 |
| val | signal_fire | 9 | 0.01 | 9 | 2 | 1.000 | 0.818 |
| train | survivor | 16 | 0.25 | 16 | 3 | 1.000 | 0.842 |
| train | survivor | 16 | 0.10 | 16 | 9 | 1.000 | 0.640 |
| train | survivor | 16 | 0.05 | 16 | 9 | 1.000 | 0.640 |
| train | survivor | 16 | 0.01 | 16 | 28 | 1.000 | 0.364 |
| train | wreckage | 65 | 0.25 | 63 | 1 | 0.969 | 0.984 |
| train | wreckage | 65 | 0.10 | 63 | 7 | 0.969 | 0.900 |
| train | wreckage | 65 | 0.05 | 63 | 26 | 0.969 | 0.708 |
| train | wreckage | 65 | 0.01 | 64 | 92 | 0.985 | 0.410 |
| train | tent | 45 | 0.25 | 45 | 3 | 1.000 | 0.938 |
| train | tent | 45 | 0.10 | 45 | 7 | 1.000 | 0.865 |
| train | tent | 45 | 0.05 | 45 | 20 | 1.000 | 0.692 |
| train | tent | 45 | 0.01 | 45 | 31 | 1.000 | 0.592 |
| train | supply_crate | 9 | 0.25 | 7 | 3 | 0.778 | 0.700 |
| train | supply_crate | 9 | 0.10 | 7 | 12 | 0.778 | 0.368 |
| train | supply_crate | 9 | 0.05 | 7 | 12 | 0.778 | 0.368 |
| train | supply_crate | 9 | 0.01 | 8 | 22 | 0.889 | 0.267 |
| train | signal_fire | 16 | 0.25 | 16 | 3 | 1.000 | 0.842 |
| train | signal_fire | 16 | 0.10 | 16 | 13 | 1.000 | 0.552 |
| train | signal_fire | 16 | 0.05 | 16 | 19 | 1.000 | 0.457 |
| train | signal_fire | 16 | 0.01 | 16 | 47 | 1.000 | 0.254 |

Matched ground-truth score distributions (best same-class IoU ≥ 0.3, 0 if none):

| Split | Class | Group | n | Min | Median | Max |
|---|---|---|---:|---:|---:|---:|
| train | survivor | 20–25 m | 1 | 0.725 | 0.725 | 0.725 |
| train | survivor | 25–35 m | 9 | 0.308 | 0.813 | 0.884 |
| train | survivor | <20 px | 16 | 0.308 | 0.743 | 0.884 |
| train | survivor | all | 16 | 0.308 | 0.743 | 0.884 |
| train | survivor | altitude other/unknown | 6 | 0.318 | 0.409 | 0.499 |
| train | survivor | nadir | 7 | 0.760 | 0.843 | 0.884 |
| train | survivor | oblique | 9 | 0.308 | 0.499 | 0.813 |
| train | wreckage | 15–20 m | 7 | 0.796 | 0.944 | 0.971 |
| train | wreckage | 20–25 m | 5 | 0.425 | 0.849 | 0.849 |
| train | wreckage | 20–50 px | 22 | 0.817 | 0.890 | 0.965 |
| train | wreckage | 25–35 m | 31 | 0.043 | 0.890 | 0.965 |
| train | wreckage | <20 px | 24 | 0.000 | 0.790 | 0.873 |
| train | wreckage | all | 65 | 0.000 | 0.854 | 0.971 |
| train | wreckage | altitude other/unknown | 22 | 0.000 | 0.847 | 0.947 |
| train | wreckage | nadir | 17 | 0.817 | 0.918 | 0.971 |
| train | wreckage | oblique | 48 | 0.000 | 0.849 | 0.965 |
| train | wreckage | ≥50 px | 19 | 0.822 | 0.944 | 0.971 |
| train | tent | 15–20 m | 3 | 0.905 | 0.905 | 0.905 |
| train | tent | 20–25 m | 10 | 0.914 | 0.934 | 0.969 |
| train | tent | 20–50 px | 23 | 0.881 | 0.934 | 0.975 |
| train | tent | 25–35 m | 17 | 0.424 | 0.926 | 0.975 |
| train | tent | <20 px | 7 | 0.424 | 0.886 | 0.925 |
| train | tent | all | 45 | 0.424 | 0.926 | 0.975 |
| train | tent | altitude other/unknown | 15 | 0.923 | 0.926 | 0.949 |
| train | tent | nadir | 18 | 0.905 | 0.936 | 0.975 |
| train | tent | oblique | 27 | 0.424 | 0.923 | 0.969 |
| train | tent | ≥50 px | 15 | 0.897 | 0.926 | 0.949 |
| train | supply_crate | 15–20 m | 3 | 0.000 | 0.878 | 0.878 |
| train | supply_crate | 20–25 m | 1 | 0.927 | 0.927 | 0.927 |
| train | supply_crate | 20–50 px | 2 | 0.878 | 0.878 | 0.878 |
| train | supply_crate | 25–35 m | 2 | 0.585 | 0.731 | 0.877 |
| train | supply_crate | <20 px | 6 | 0.039 | 0.684 | 0.927 |
| train | supply_crate | all | 9 | 0.000 | 0.684 | 0.927 |
| train | supply_crate | altitude other/unknown | 3 | 0.039 | 0.684 | 0.684 |
| train | supply_crate | oblique | 9 | 0.000 | 0.684 | 0.927 |
| train | supply_crate | ≥50 px | 1 | 0.000 | 0.000 | 0.000 |
| train | signal_fire | 20–25 m | 4 | 0.408 | 0.408 | 0.854 |
| train | signal_fire | 20–50 px | 6 | 0.817 | 0.830 | 0.957 |
| train | signal_fire | 25–35 m | 12 | 0.259 | 0.799 | 0.957 |
| train | signal_fire | <20 px | 10 | 0.259 | 0.697 | 0.854 |
| train | signal_fire | all | 16 | 0.259 | 0.781 | 0.957 |
| train | signal_fire | oblique | 16 | 0.259 | 0.781 | 0.957 |
| val | survivor | 20–25 m | 1 | 0.904 | 0.904 | 0.904 |
| val | survivor | 25–35 m | 4 | 0.742 | 0.817 | 0.931 |
| val | survivor | <20 px | 5 | 0.742 | 0.833 | 0.931 |
| val | survivor | all | 5 | 0.742 | 0.833 | 0.931 |
| val | survivor | nadir | 2 | 0.742 | 0.837 | 0.931 |
| val | survivor | oblique | 3 | 0.801 | 0.833 | 0.904 |
| val | wreckage | 15–20 m | 2 | 0.844 | 0.908 | 0.973 |
| val | wreckage | 20–25 m | 2 | 0.552 | 0.762 | 0.972 |
| val | wreckage | 20–50 px | 6 | 0.728 | 0.852 | 0.972 |
| val | wreckage | 25–35 m | 10 | 0.369 | 0.803 | 0.950 |
| val | wreckage | <20 px | 4 | 0.369 | 0.512 | 0.569 |
| val | wreckage | all | 14 | 0.369 | 0.827 | 0.973 |
| val | wreckage | nadir | 3 | 0.795 | 0.844 | 0.910 |
| val | wreckage | oblique | 11 | 0.369 | 0.811 | 0.973 |
| val | wreckage | ≥50 px | 4 | 0.844 | 0.930 | 0.973 |
| val | tent | 15–20 m | 1 | 0.976 | 0.976 | 0.976 |
| val | tent | 20–25 m | 1 | 0.589 | 0.589 | 0.589 |
| val | tent | 20–50 px | 8 | 0.589 | 0.939 | 0.976 |
| val | tent | 25–35 m | 9 | 0.373 | 0.914 | 0.957 |
| val | tent | <20 px | 3 | 0.373 | 0.385 | 0.704 |
| val | tent | all | 11 | 0.373 | 0.914 | 0.976 |
| val | tent | nadir | 3 | 0.923 | 0.956 | 0.957 |
| val | tent | oblique | 8 | 0.373 | 0.808 | 0.976 |
| val | supply_crate | 15–20 m | 1 | 0.818 | 0.818 | 0.818 |
| val | supply_crate | 20–25 m | 3 | 0.817 | 0.864 | 0.870 |
| val | supply_crate | 20–50 px | 2 | 0.817 | 0.817 | 0.818 |
| val | supply_crate | 25–35 m | 4 | 0.307 | 0.914 | 0.939 |
| val | supply_crate | <20 px | 6 | 0.307 | 0.890 | 0.939 |
| val | supply_crate | all | 8 | 0.307 | 0.867 | 0.939 |
| val | supply_crate | nadir | 1 | 0.918 | 0.918 | 0.918 |
| val | supply_crate | oblique | 7 | 0.307 | 0.864 | 0.939 |
| val | signal_fire | 15–20 m | 2 | 0.843 | 0.893 | 0.942 |
| val | signal_fire | 20–25 m | 1 | 0.924 | 0.924 | 0.924 |
| val | signal_fire | 20–50 px | 6 | 0.800 | 0.911 | 0.942 |
| val | signal_fire | 25–35 m | 5 | 0.321 | 0.833 | 0.898 |
| val | signal_fire | <20 px | 2 | 0.321 | 0.597 | 0.873 |
| val | signal_fire | all | 9 | 0.321 | 0.873 | 0.942 |
| val | signal_fire | altitude other/unknown | 1 | 0.925 | 0.925 | 0.925 |
| val | signal_fire | nadir | 3 | 0.833 | 0.898 | 0.925 |
| val | signal_fire | oblique | 6 | 0.321 | 0.858 | 0.942 |
| val | signal_fire | ≥50 px | 1 | 0.843 | 0.843 | 0.843 |

## 960, 2×2 tiles

| Split | Class | Ground truth | Threshold | TP | FP | Recall | Precision |
|---|---|---:|---:|---:|---:|---:|---:|
| val | survivor | 5 | 0.25 | 4 | 27 | 0.800 | 0.129 |
| val | survivor | 5 | 0.10 | 4 | 51 | 0.800 | 0.073 |
| val | survivor | 5 | 0.05 | 4 | 68 | 0.800 | 0.056 |
| val | survivor | 5 | 0.01 | 5 | 119 | 1.000 | 0.040 |
| val | wreckage | 14 | 0.25 | 12 | 22 | 0.857 | 0.353 |
| val | wreckage | 14 | 0.10 | 13 | 44 | 0.929 | 0.228 |
| val | wreckage | 14 | 0.05 | 14 | 70 | 1.000 | 0.167 |
| val | wreckage | 14 | 0.01 | 14 | 139 | 1.000 | 0.092 |
| val | tent | 11 | 0.25 | 11 | 6 | 1.000 | 0.647 |
| val | tent | 11 | 0.10 | 11 | 18 | 1.000 | 0.379 |
| val | tent | 11 | 0.05 | 11 | 23 | 1.000 | 0.324 |
| val | tent | 11 | 0.01 | 11 | 42 | 1.000 | 0.208 |
| val | supply_crate | 8 | 0.25 | 7 | 6 | 0.875 | 0.538 |
| val | supply_crate | 8 | 0.10 | 7 | 8 | 0.875 | 0.467 |
| val | supply_crate | 8 | 0.05 | 7 | 12 | 0.875 | 0.368 |
| val | supply_crate | 8 | 0.01 | 7 | 21 | 0.875 | 0.250 |
| val | signal_fire | 9 | 0.25 | 8 | 1 | 0.889 | 0.889 |
| val | signal_fire | 9 | 0.10 | 9 | 5 | 1.000 | 0.643 |
| val | signal_fire | 9 | 0.05 | 9 | 7 | 1.000 | 0.562 |
| val | signal_fire | 9 | 0.01 | 9 | 18 | 1.000 | 0.333 |
| train | survivor | 16 | 0.25 | 14 | 16 | 0.875 | 0.467 |
| train | survivor | 16 | 0.10 | 14 | 69 | 0.875 | 0.169 |
| train | survivor | 16 | 0.05 | 15 | 95 | 0.938 | 0.136 |
| train | survivor | 16 | 0.01 | 15 | 211 | 0.938 | 0.066 |
| train | wreckage | 65 | 0.25 | 55 | 83 | 0.846 | 0.399 |
| train | wreckage | 65 | 0.10 | 55 | 127 | 0.846 | 0.302 |
| train | wreckage | 65 | 0.05 | 55 | 198 | 0.846 | 0.217 |
| train | wreckage | 65 | 0.01 | 55 | 479 | 0.846 | 0.103 |
| train | tent | 45 | 0.25 | 36 | 113 | 0.800 | 0.242 |
| train | tent | 45 | 0.10 | 36 | 140 | 0.800 | 0.205 |
| train | tent | 45 | 0.05 | 36 | 205 | 0.800 | 0.149 |
| train | tent | 45 | 0.01 | 36 | 306 | 0.800 | 0.105 |
| train | supply_crate | 9 | 0.25 | 7 | 11 | 0.778 | 0.389 |
| train | supply_crate | 9 | 0.10 | 7 | 18 | 0.778 | 0.280 |
| train | supply_crate | 9 | 0.05 | 7 | 24 | 0.778 | 0.226 |
| train | supply_crate | 9 | 0.01 | 7 | 40 | 0.778 | 0.149 |
| train | signal_fire | 16 | 0.25 | 16 | 26 | 1.000 | 0.381 |
| train | signal_fire | 16 | 0.10 | 16 | 53 | 1.000 | 0.232 |
| train | signal_fire | 16 | 0.05 | 16 | 66 | 1.000 | 0.195 |
| train | signal_fire | 16 | 0.01 | 16 | 138 | 1.000 | 0.104 |

Matched ground-truth score distributions (best same-class IoU ≥ 0.3, 0 if none):

| Split | Class | Group | n | Min | Median | Max |
|---|---|---|---:|---:|---:|---:|
| train | survivor | 20–25 m | 1 | 0.089 | 0.089 | 0.089 |
| train | survivor | 25–35 m | 9 | 0.000 | 0.733 | 0.850 |
| train | survivor | <20 px | 16 | 0.000 | 0.632 | 0.850 |
| train | survivor | all | 16 | 0.000 | 0.632 | 0.850 |
| train | survivor | altitude other/unknown | 6 | 0.601 | 0.632 | 0.663 |
| train | survivor | nadir | 7 | 0.293 | 0.733 | 0.819 |
| train | survivor | oblique | 9 | 0.000 | 0.601 | 0.850 |
| train | wreckage | 15–20 m | 7 | 0.490 | 0.585 | 0.645 |
| train | wreckage | 20–25 m | 5 | 0.336 | 0.411 | 0.805 |
| train | wreckage | 20–50 px | 22 | 0.873 | 0.902 | 0.969 |
| train | wreckage | 25–35 m | 31 | 0.434 | 0.873 | 0.969 |
| train | wreckage | <20 px | 24 | 0.000 | 0.651 | 0.915 |
| train | wreckage | all | 65 | 0.000 | 0.784 | 0.969 |
| train | wreckage | altitude other/unknown | 22 | 0.000 | 0.267 | 0.952 |
| train | wreckage | nadir | 17 | 0.000 | 0.884 | 0.969 |
| train | wreckage | oblique | 48 | 0.000 | 0.651 | 0.952 |
| train | wreckage | ≥50 px | 19 | 0.000 | 0.411 | 0.645 |
| train | tent | 15–20 m | 3 | 0.749 | 0.749 | 0.749 |
| train | tent | 20–25 m | 10 | 0.000 | 0.901 | 0.946 |
| train | tent | 20–50 px | 23 | 0.000 | 0.905 | 0.970 |
| train | tent | 25–35 m | 17 | 0.776 | 0.905 | 0.970 |
| train | tent | <20 px | 7 | 0.776 | 0.886 | 0.962 |
| train | tent | all | 45 | 0.000 | 0.901 | 0.970 |
| train | tent | altitude other/unknown | 15 | 0.000 | 0.887 | 0.962 |
| train | tent | nadir | 18 | 0.000 | 0.825 | 0.921 |
| train | tent | oblique | 27 | 0.000 | 0.911 | 0.970 |
| train | tent | ≥50 px | 15 | 0.000 | 0.859 | 0.943 |
| train | supply_crate | 15–20 m | 3 | 0.000 | 0.895 | 0.895 |
| train | supply_crate | 20–25 m | 1 | 0.959 | 0.959 | 0.959 |
| train | supply_crate | 20–50 px | 2 | 0.895 | 0.895 | 0.895 |
| train | supply_crate | 25–35 m | 2 | 0.599 | 0.717 | 0.835 |
| train | supply_crate | <20 px | 6 | 0.000 | 0.660 | 0.959 |
| train | supply_crate | all | 9 | 0.000 | 0.660 | 0.959 |
| train | supply_crate | altitude other/unknown | 3 | 0.000 | 0.660 | 0.660 |
| train | supply_crate | oblique | 9 | 0.000 | 0.660 | 0.959 |
| train | supply_crate | ≥50 px | 1 | 0.000 | 0.000 | 0.000 |
| train | signal_fire | 20–25 m | 4 | 0.342 | 0.342 | 0.796 |
| train | signal_fire | 20–50 px | 6 | 0.431 | 0.613 | 0.955 |
| train | signal_fire | 25–35 m | 12 | 0.431 | 0.755 | 0.955 |
| train | signal_fire | <20 px | 10 | 0.342 | 0.735 | 0.863 |
| train | signal_fire | all | 16 | 0.342 | 0.735 | 0.955 |
| train | signal_fire | oblique | 16 | 0.342 | 0.735 | 0.955 |
| val | survivor | 20–25 m | 1 | 0.507 | 0.507 | 0.507 |
| val | survivor | 25–35 m | 4 | 0.032 | 0.544 | 0.777 |
| val | survivor | <20 px | 5 | 0.032 | 0.507 | 0.777 |
| val | survivor | all | 5 | 0.032 | 0.507 | 0.777 |
| val | survivor | nadir | 2 | 0.479 | 0.628 | 0.777 |
| val | survivor | oblique | 3 | 0.032 | 0.507 | 0.609 |
| val | wreckage | 15–20 m | 2 | 0.095 | 0.242 | 0.389 |
| val | wreckage | 20–25 m | 2 | 0.795 | 0.852 | 0.908 |
| val | wreckage | 20–50 px | 6 | 0.421 | 0.869 | 0.917 |
| val | wreckage | 25–35 m | 10 | 0.137 | 0.537 | 0.917 |
| val | wreckage | <20 px | 4 | 0.326 | 0.641 | 0.795 |
| val | wreckage | all | 14 | 0.095 | 0.537 | 0.917 |
| val | wreckage | nadir | 3 | 0.389 | 0.845 | 0.917 |
| val | wreckage | oblique | 11 | 0.095 | 0.524 | 0.908 |
| val | wreckage | ≥50 px | 4 | 0.095 | 0.263 | 0.461 |
| val | tent | 15–20 m | 1 | 0.926 | 0.926 | 0.926 |
| val | tent | 20–25 m | 1 | 0.621 | 0.621 | 0.621 |
| val | tent | 20–50 px | 8 | 0.621 | 0.924 | 0.938 |
| val | tent | 25–35 m | 9 | 0.522 | 0.897 | 0.938 |
| val | tent | <20 px | 3 | 0.522 | 0.700 | 0.710 |
| val | tent | all | 11 | 0.522 | 0.897 | 0.938 |
| val | tent | nadir | 3 | 0.922 | 0.932 | 0.938 |
| val | tent | oblique | 8 | 0.522 | 0.751 | 0.928 |
| val | supply_crate | 15–20 m | 1 | 0.003 | 0.003 | 0.003 |
| val | supply_crate | 20–25 m | 3 | 0.672 | 0.751 | 0.794 |
| val | supply_crate | 20–50 px | 2 | 0.003 | 0.338 | 0.672 |
| val | supply_crate | 25–35 m | 4 | 0.678 | 0.905 | 0.934 |
| val | supply_crate | <20 px | 6 | 0.678 | 0.845 | 0.934 |
| val | supply_crate | all | 8 | 0.003 | 0.772 | 0.934 |
| val | supply_crate | nadir | 1 | 0.897 | 0.897 | 0.897 |
| val | supply_crate | oblique | 7 | 0.003 | 0.751 | 0.934 |
| val | signal_fire | 15–20 m | 2 | 0.101 | 0.368 | 0.635 |
| val | signal_fire | 20–25 m | 1 | 0.731 | 0.731 | 0.731 |
| val | signal_fire | 20–50 px | 6 | 0.635 | 0.809 | 0.934 |
| val | signal_fire | 25–35 m | 5 | 0.785 | 0.836 | 0.875 |
| val | signal_fire | <20 px | 2 | 0.836 | 0.856 | 0.875 |
| val | signal_fire | all | 9 | 0.101 | 0.832 | 0.934 |
| val | signal_fire | altitude other/unknown | 1 | 0.934 | 0.934 | 0.934 |
| val | signal_fire | nadir | 3 | 0.832 | 0.854 | 0.934 |
| val | signal_fire | oblique | 6 | 0.101 | 0.758 | 0.875 |
| val | signal_fire | ≥50 px | 1 | 0.101 | 0.101 | 0.101 |

## 1280, full frame

| Split | Class | Ground truth | Threshold | TP | FP | Recall | Precision |
|---|---|---:|---:|---:|---:|---:|---:|
| val | survivor | 5 | 0.25 | 5 | 10 | 1.000 | 0.333 |
| val | survivor | 5 | 0.10 | 5 | 22 | 1.000 | 0.185 |
| val | survivor | 5 | 0.05 | 5 | 30 | 1.000 | 0.143 |
| val | survivor | 5 | 0.01 | 5 | 56 | 1.000 | 0.082 |
| val | wreckage | 14 | 0.25 | 13 | 6 | 0.929 | 0.684 |
| val | wreckage | 14 | 0.10 | 14 | 10 | 1.000 | 0.583 |
| val | wreckage | 14 | 0.05 | 14 | 19 | 1.000 | 0.424 |
| val | wreckage | 14 | 0.01 | 14 | 43 | 1.000 | 0.246 |
| val | tent | 11 | 0.25 | 10 | 2 | 0.909 | 0.833 |
| val | tent | 11 | 0.10 | 11 | 2 | 1.000 | 0.846 |
| val | tent | 11 | 0.05 | 11 | 4 | 1.000 | 0.733 |
| val | tent | 11 | 0.01 | 11 | 7 | 1.000 | 0.611 |
| val | supply_crate | 8 | 0.25 | 8 | 0 | 1.000 | 1.000 |
| val | supply_crate | 8 | 0.10 | 8 | 1 | 1.000 | 0.889 |
| val | supply_crate | 8 | 0.05 | 8 | 1 | 1.000 | 0.889 |
| val | supply_crate | 8 | 0.01 | 8 | 6 | 1.000 | 0.571 |
| val | signal_fire | 9 | 0.25 | 9 | 0 | 1.000 | 1.000 |
| val | signal_fire | 9 | 0.10 | 9 | 1 | 1.000 | 0.900 |
| val | signal_fire | 9 | 0.05 | 9 | 2 | 1.000 | 0.818 |
| val | signal_fire | 9 | 0.01 | 9 | 3 | 1.000 | 0.750 |
| train | survivor | 16 | 0.25 | 16 | 10 | 1.000 | 0.615 |
| train | survivor | 16 | 0.10 | 16 | 27 | 1.000 | 0.372 |
| train | survivor | 16 | 0.05 | 16 | 48 | 1.000 | 0.250 |
| train | survivor | 16 | 0.01 | 16 | 112 | 1.000 | 0.125 |
| train | wreckage | 65 | 0.25 | 54 | 22 | 0.831 | 0.711 |
| train | wreckage | 65 | 0.10 | 64 | 50 | 0.985 | 0.561 |
| train | wreckage | 65 | 0.05 | 64 | 72 | 0.985 | 0.471 |
| train | wreckage | 65 | 0.01 | 64 | 161 | 0.985 | 0.284 |
| train | tent | 45 | 0.25 | 45 | 3 | 1.000 | 0.938 |
| train | tent | 45 | 0.10 | 45 | 25 | 1.000 | 0.643 |
| train | tent | 45 | 0.05 | 45 | 41 | 1.000 | 0.523 |
| train | tent | 45 | 0.01 | 45 | 60 | 1.000 | 0.429 |
| train | supply_crate | 9 | 0.25 | 7 | 8 | 0.778 | 0.467 |
| train | supply_crate | 9 | 0.10 | 7 | 14 | 0.778 | 0.333 |
| train | supply_crate | 9 | 0.05 | 7 | 14 | 0.778 | 0.333 |
| train | supply_crate | 9 | 0.01 | 7 | 18 | 0.778 | 0.280 |
| train | signal_fire | 16 | 0.25 | 13 | 7 | 0.812 | 0.650 |
| train | signal_fire | 16 | 0.10 | 16 | 20 | 1.000 | 0.444 |
| train | signal_fire | 16 | 0.05 | 16 | 30 | 1.000 | 0.348 |
| train | signal_fire | 16 | 0.01 | 16 | 43 | 1.000 | 0.271 |

Matched ground-truth score distributions (best same-class IoU ≥ 0.3, 0 if none):

| Split | Class | Group | n | Min | Median | Max |
|---|---|---|---:|---:|---:|---:|
| train | survivor | 20–25 m | 1 | 0.366 | 0.366 | 0.366 |
| train | survivor | 25–35 m | 9 | 0.303 | 0.873 | 0.945 |
| train | survivor | <20 px | 16 | 0.303 | 0.802 | 0.945 |
| train | survivor | all | 16 | 0.303 | 0.802 | 0.945 |
| train | survivor | altitude other/unknown | 6 | 0.657 | 0.772 | 0.888 |
| train | survivor | nadir | 7 | 0.731 | 0.873 | 0.945 |
| train | survivor | oblique | 9 | 0.303 | 0.657 | 0.903 |
| train | wreckage | 15–20 m | 7 | 0.515 | 0.905 | 0.934 |
| train | wreckage | 20–25 m | 5 | 0.588 | 0.588 | 0.752 |
| train | wreckage | 20–50 px | 22 | 0.820 | 0.941 | 0.983 |
| train | wreckage | 25–35 m | 31 | 0.161 | 0.886 | 0.983 |
| train | wreckage | <20 px | 24 | 0.000 | 0.691 | 0.886 |
| train | wreckage | all | 65 | 0.000 | 0.833 | 0.983 |
| train | wreckage | altitude other/unknown | 22 | 0.000 | 0.456 | 0.941 |
| train | wreckage | nadir | 17 | 0.231 | 0.934 | 0.983 |
| train | wreckage | oblique | 48 | 0.000 | 0.759 | 0.977 |
| train | wreckage | ≥50 px | 19 | 0.161 | 0.588 | 0.965 |
| train | tent | 15–20 m | 3 | 0.909 | 0.909 | 0.909 |
| train | tent | 20–25 m | 10 | 0.891 | 0.920 | 0.973 |
| train | tent | 20–50 px | 23 | 0.891 | 0.924 | 0.973 |
| train | tent | 25–35 m | 17 | 0.362 | 0.924 | 0.968 |
| train | tent | <20 px | 7 | 0.362 | 0.881 | 0.896 |
| train | tent | all | 45 | 0.362 | 0.924 | 0.973 |
| train | tent | altitude other/unknown | 15 | 0.551 | 0.932 | 0.953 |
| train | tent | nadir | 18 | 0.551 | 0.932 | 0.968 |
| train | tent | oblique | 27 | 0.362 | 0.924 | 0.973 |
| train | tent | ≥50 px | 15 | 0.551 | 0.932 | 0.953 |
| train | supply_crate | 15–20 m | 3 | 0.000 | 0.930 | 0.930 |
| train | supply_crate | 20–25 m | 1 | 0.964 | 0.964 | 0.964 |
| train | supply_crate | 20–50 px | 2 | 0.930 | 0.930 | 0.930 |
| train | supply_crate | 25–35 m | 2 | 0.447 | 0.611 | 0.774 |
| train | supply_crate | <20 px | 6 | 0.000 | 0.445 | 0.964 |
| train | supply_crate | all | 9 | 0.000 | 0.447 | 0.964 |
| train | supply_crate | altitude other/unknown | 3 | 0.000 | 0.442 | 0.442 |
| train | supply_crate | oblique | 9 | 0.000 | 0.447 | 0.964 |
| train | supply_crate | ≥50 px | 1 | 0.000 | 0.000 | 0.000 |
| train | signal_fire | 20–25 m | 4 | 0.116 | 0.116 | 0.860 |
| train | signal_fire | 20–50 px | 6 | 0.688 | 0.771 | 0.936 |
| train | signal_fire | 25–35 m | 12 | 0.366 | 0.809 | 0.936 |
| train | signal_fire | <20 px | 10 | 0.116 | 0.809 | 0.860 |
| train | signal_fire | all | 16 | 0.116 | 0.809 | 0.936 |
| train | signal_fire | oblique | 16 | 0.116 | 0.809 | 0.936 |
| val | survivor | 20–25 m | 1 | 0.790 | 0.790 | 0.790 |
| val | survivor | 25–35 m | 4 | 0.808 | 0.827 | 0.908 |
| val | survivor | <20 px | 5 | 0.790 | 0.813 | 0.908 |
| val | survivor | all | 5 | 0.790 | 0.813 | 0.908 |
| val | survivor | nadir | 2 | 0.808 | 0.824 | 0.841 |
| val | survivor | oblique | 3 | 0.790 | 0.813 | 0.908 |
| val | wreckage | 15–20 m | 2 | 0.711 | 0.828 | 0.946 |
| val | wreckage | 20–25 m | 2 | 0.720 | 0.846 | 0.971 |
| val | wreckage | 20–50 px | 6 | 0.709 | 0.954 | 0.971 |
| val | wreckage | 25–35 m | 10 | 0.229 | 0.780 | 0.965 |
| val | wreckage | <20 px | 4 | 0.229 | 0.441 | 0.720 |
| val | wreckage | all | 14 | 0.229 | 0.780 | 0.971 |
| val | wreckage | nadir | 3 | 0.711 | 0.951 | 0.965 |
| val | wreckage | oblique | 11 | 0.229 | 0.756 | 0.971 |
| val | wreckage | ≥50 px | 4 | 0.711 | 0.821 | 0.946 |
| val | tent | 15–20 m | 1 | 0.945 | 0.945 | 0.945 |
| val | tent | 20–25 m | 1 | 0.775 | 0.775 | 0.775 |
| val | tent | 20–50 px | 8 | 0.775 | 0.934 | 0.964 |
| val | tent | 25–35 m | 9 | 0.247 | 0.918 | 0.964 |
| val | tent | <20 px | 3 | 0.247 | 0.525 | 0.661 |
| val | tent | all | 11 | 0.247 | 0.918 | 0.964 |
| val | tent | nadir | 3 | 0.918 | 0.941 | 0.964 |
| val | tent | oblique | 8 | 0.247 | 0.837 | 0.954 |
| val | supply_crate | 15–20 m | 1 | 0.562 | 0.562 | 0.562 |
| val | supply_crate | 20–25 m | 3 | 0.730 | 0.904 | 0.912 |
| val | supply_crate | 20–50 px | 2 | 0.562 | 0.733 | 0.904 |
| val | supply_crate | 25–35 m | 4 | 0.883 | 0.893 | 0.961 |
| val | supply_crate | <20 px | 6 | 0.730 | 0.893 | 0.961 |
| val | supply_crate | all | 8 | 0.562 | 0.893 | 0.961 |
| val | supply_crate | nadir | 1 | 0.904 | 0.904 | 0.904 |
| val | supply_crate | oblique | 7 | 0.562 | 0.883 | 0.961 |
| val | signal_fire | 15–20 m | 2 | 0.731 | 0.792 | 0.854 |
| val | signal_fire | 20–25 m | 1 | 0.939 | 0.939 | 0.939 |
| val | signal_fire | 20–50 px | 6 | 0.811 | 0.897 | 0.944 |
| val | signal_fire | 25–35 m | 5 | 0.545 | 0.858 | 0.924 |
| val | signal_fire | <20 px | 2 | 0.545 | 0.702 | 0.858 |
| val | signal_fire | all | 9 | 0.545 | 0.858 | 0.944 |
| val | signal_fire | altitude other/unknown | 1 | 0.944 | 0.944 | 0.944 |
| val | signal_fire | nadir | 3 | 0.811 | 0.924 | 0.944 |
| val | signal_fire | oblique | 6 | 0.545 | 0.856 | 0.939 |
| val | signal_fire | ≥50 px | 1 | 0.731 | 0.731 | 0.731 |

## 1280, 2×2 tiles

| Split | Class | Ground truth | Threshold | TP | FP | Recall | Precision |
|---|---|---:|---:|---:|---:|---:|---:|
| val | survivor | 5 | 0.25 | 2 | 6 | 0.400 | 0.250 |
| val | survivor | 5 | 0.10 | 3 | 28 | 0.600 | 0.097 |
| val | survivor | 5 | 0.05 | 4 | 41 | 0.800 | 0.089 |
| val | survivor | 5 | 0.01 | 5 | 83 | 1.000 | 0.057 |
| val | wreckage | 14 | 0.25 | 10 | 56 | 0.714 | 0.152 |
| val | wreckage | 14 | 0.10 | 12 | 84 | 0.857 | 0.125 |
| val | wreckage | 14 | 0.05 | 12 | 113 | 0.857 | 0.096 |
| val | wreckage | 14 | 0.01 | 12 | 250 | 0.857 | 0.046 |
| val | tent | 11 | 0.25 | 11 | 26 | 1.000 | 0.297 |
| val | tent | 11 | 0.10 | 11 | 56 | 1.000 | 0.164 |
| val | tent | 11 | 0.05 | 11 | 77 | 1.000 | 0.125 |
| val | tent | 11 | 0.01 | 11 | 135 | 1.000 | 0.075 |
| val | supply_crate | 8 | 0.25 | 6 | 6 | 0.750 | 0.500 |
| val | supply_crate | 8 | 0.10 | 7 | 16 | 0.875 | 0.304 |
| val | supply_crate | 8 | 0.05 | 7 | 25 | 0.875 | 0.219 |
| val | supply_crate | 8 | 0.01 | 7 | 39 | 0.875 | 0.152 |
| val | signal_fire | 9 | 0.25 | 8 | 10 | 0.889 | 0.444 |
| val | signal_fire | 9 | 0.10 | 8 | 18 | 0.889 | 0.308 |
| val | signal_fire | 9 | 0.05 | 8 | 31 | 0.889 | 0.205 |
| val | signal_fire | 9 | 0.01 | 9 | 62 | 1.000 | 0.127 |
| train | survivor | 16 | 0.25 | 11 | 10 | 0.688 | 0.524 |
| train | survivor | 16 | 0.10 | 14 | 43 | 0.875 | 0.246 |
| train | survivor | 16 | 0.05 | 15 | 59 | 0.938 | 0.203 |
| train | survivor | 16 | 0.01 | 15 | 159 | 0.938 | 0.086 |
| train | wreckage | 65 | 0.25 | 45 | 145 | 0.692 | 0.237 |
| train | wreckage | 65 | 0.10 | 49 | 261 | 0.754 | 0.158 |
| train | wreckage | 65 | 0.05 | 49 | 390 | 0.754 | 0.112 |
| train | wreckage | 65 | 0.01 | 55 | 1006 | 0.846 | 0.052 |
| train | tent | 45 | 0.25 | 33 | 153 | 0.733 | 0.177 |
| train | tent | 45 | 0.10 | 33 | 255 | 0.733 | 0.115 |
| train | tent | 45 | 0.05 | 33 | 368 | 0.733 | 0.082 |
| train | tent | 45 | 0.01 | 33 | 574 | 0.733 | 0.054 |
| train | supply_crate | 9 | 0.25 | 5 | 14 | 0.556 | 0.263 |
| train | supply_crate | 9 | 0.10 | 5 | 22 | 0.556 | 0.185 |
| train | supply_crate | 9 | 0.05 | 5 | 28 | 0.556 | 0.152 |
| train | supply_crate | 9 | 0.01 | 7 | 67 | 0.778 | 0.095 |
| train | signal_fire | 16 | 0.25 | 13 | 55 | 0.812 | 0.191 |
| train | signal_fire | 16 | 0.10 | 13 | 107 | 0.812 | 0.108 |
| train | signal_fire | 16 | 0.05 | 16 | 153 | 1.000 | 0.095 |
| train | signal_fire | 16 | 0.01 | 16 | 254 | 1.000 | 0.059 |

Matched ground-truth score distributions (best same-class IoU ≥ 0.3, 0 if none):

| Split | Class | Group | n | Min | Median | Max |
|---|---|---|---:|---:|---:|---:|
| train | survivor | 20–25 m | 1 | 0.062 | 0.062 | 0.062 |
| train | survivor | 25–35 m | 9 | 0.000 | 0.552 | 0.779 |
| train | survivor | <20 px | 16 | 0.000 | 0.552 | 0.783 |
| train | survivor | all | 16 | 0.000 | 0.552 | 0.783 |
| train | survivor | altitude other/unknown | 6 | 0.136 | 0.460 | 0.783 |
| train | survivor | nadir | 7 | 0.411 | 0.552 | 0.779 |
| train | survivor | oblique | 9 | 0.000 | 0.136 | 0.783 |
| train | wreckage | 15–20 m | 7 | 0.039 | 0.115 | 0.646 |
| train | wreckage | 20–25 m | 5 | 0.035 | 0.035 | 0.773 |
| train | wreckage | 20–50 px | 22 | 0.543 | 0.775 | 0.943 |
| train | wreckage | 25–35 m | 31 | 0.113 | 0.692 | 0.880 |
| train | wreckage | <20 px | 24 | 0.000 | 0.625 | 0.880 |
| train | wreckage | all | 65 | 0.000 | 0.579 | 0.943 |
| train | wreckage | altitude other/unknown | 22 | 0.000 | 0.443 | 0.943 |
| train | wreckage | nadir | 17 | 0.000 | 0.754 | 0.852 |
| train | wreckage | oblique | 48 | 0.000 | 0.564 | 0.943 |
| train | wreckage | ≥50 px | 19 | 0.000 | 0.035 | 0.115 |
| train | tent | 15–20 m | 3 | 0.843 | 0.843 | 0.843 |
| train | tent | 20–25 m | 10 | 0.000 | 0.873 | 0.934 |
| train | tent | 20–50 px | 23 | 0.000 | 0.873 | 0.934 |
| train | tent | 25–35 m | 17 | 0.806 | 0.885 | 0.932 |
| train | tent | <20 px | 7 | 0.806 | 0.840 | 0.932 |
| train | tent | all | 45 | 0.000 | 0.850 | 0.934 |
| train | tent | altitude other/unknown | 15 | 0.000 | 0.000 | 0.840 |
| train | tent | nadir | 18 | 0.000 | 0.850 | 0.907 |
| train | tent | oblique | 27 | 0.000 | 0.850 | 0.934 |
| train | tent | ≥50 px | 15 | 0.000 | 0.000 | 0.874 |
| train | supply_crate | 15–20 m | 3 | 0.000 | 0.035 | 0.035 |
| train | supply_crate | 20–25 m | 1 | 0.781 | 0.781 | 0.781 |
| train | supply_crate | 20–50 px | 2 | 0.035 | 0.035 | 0.035 |
| train | supply_crate | 25–35 m | 2 | 0.555 | 0.693 | 0.831 |
| train | supply_crate | <20 px | 6 | 0.000 | 0.409 | 0.831 |
| train | supply_crate | all | 9 | 0.000 | 0.264 | 0.831 |
| train | supply_crate | altitude other/unknown | 3 | 0.000 | 0.264 | 0.264 |
| train | supply_crate | oblique | 9 | 0.000 | 0.264 | 0.831 |
| train | supply_crate | ≥50 px | 1 | 0.000 | 0.000 | 0.000 |
| train | signal_fire | 20–25 m | 4 | 0.379 | 0.379 | 0.818 |
| train | signal_fire | 20–50 px | 6 | 0.062 | 0.336 | 0.930 |
| train | signal_fire | 25–35 m | 12 | 0.062 | 0.828 | 0.930 |
| train | signal_fire | <20 px | 10 | 0.379 | 0.823 | 0.882 |
| train | signal_fire | all | 16 | 0.062 | 0.777 | 0.930 |
| train | signal_fire | oblique | 16 | 0.062 | 0.777 | 0.930 |
| val | survivor | 20–25 m | 1 | 0.250 | 0.250 | 0.250 |
| val | survivor | 25–35 m | 4 | 0.038 | 0.314 | 0.612 |
| val | survivor | <20 px | 5 | 0.038 | 0.250 | 0.612 |
| val | survivor | all | 5 | 0.038 | 0.250 | 0.612 |
| val | survivor | nadir | 2 | 0.038 | 0.325 | 0.612 |
| val | survivor | oblique | 3 | 0.059 | 0.250 | 0.568 |
| val | wreckage | 15–20 m | 2 | 0.000 | 0.001 | 0.002 |
| val | wreckage | 20–25 m | 2 | 0.564 | 0.677 | 0.791 |
| val | wreckage | 20–50 px | 6 | 0.308 | 0.642 | 0.919 |
| val | wreckage | 25–35 m | 10 | 0.134 | 0.569 | 0.919 |
| val | wreckage | <20 px | 4 | 0.427 | 0.686 | 0.838 |
| val | wreckage | all | 14 | 0.000 | 0.560 | 0.919 |
| val | wreckage | nadir | 3 | 0.000 | 0.308 | 0.919 |
| val | wreckage | oblique | 11 | 0.002 | 0.564 | 0.838 |
| val | wreckage | ≥50 px | 4 | 0.000 | 0.068 | 0.146 |
| val | tent | 15–20 m | 1 | 0.892 | 0.892 | 0.892 |
| val | tent | 20–25 m | 1 | 0.793 | 0.793 | 0.793 |
| val | tent | 20–50 px | 8 | 0.645 | 0.913 | 0.954 |
| val | tent | 25–35 m | 9 | 0.645 | 0.909 | 0.954 |
| val | tent | <20 px | 3 | 0.743 | 0.871 | 0.909 |
| val | tent | all | 11 | 0.645 | 0.892 | 0.954 |
| val | tent | nadir | 3 | 0.937 | 0.952 | 0.954 |
| val | tent | oblique | 8 | 0.645 | 0.880 | 0.934 |
| val | supply_crate | 15–20 m | 1 | 0.002 | 0.002 | 0.002 |
| val | supply_crate | 20–25 m | 3 | 0.212 | 0.489 | 0.579 |
| val | supply_crate | 20–50 px | 2 | 0.002 | 0.107 | 0.212 |
| val | supply_crate | 25–35 m | 4 | 0.592 | 0.797 | 0.958 |
| val | supply_crate | <20 px | 6 | 0.489 | 0.634 | 0.958 |
| val | supply_crate | all | 8 | 0.002 | 0.586 | 0.958 |
| val | supply_crate | nadir | 1 | 0.675 | 0.675 | 0.675 |
| val | supply_crate | oblique | 7 | 0.002 | 0.579 | 0.958 |
| val | signal_fire | 15–20 m | 2 | 0.042 | 0.162 | 0.281 |
| val | signal_fire | 20–25 m | 1 | 0.633 | 0.633 | 0.633 |
| val | signal_fire | 20–50 px | 6 | 0.281 | 0.643 | 0.842 |
| val | signal_fire | 25–35 m | 5 | 0.589 | 0.670 | 0.857 |
| val | signal_fire | <20 px | 2 | 0.670 | 0.763 | 0.857 |
| val | signal_fire | all | 9 | 0.042 | 0.654 | 0.857 |
| val | signal_fire | altitude other/unknown | 1 | 0.842 | 0.842 | 0.842 |
| val | signal_fire | nadir | 3 | 0.654 | 0.799 | 0.842 |
| val | signal_fire | oblique | 6 | 0.042 | 0.611 | 0.857 |
| val | signal_fire | ≥50 px | 1 | 0.042 | 0.042 | 0.042 |

## Outstanding

Downscale/crop experiment, saved Webots frame analysis and validation-only threshold selection are not included in this report. These results alone do not establish the cause of the Webots miss or authorize a flight configuration.

At 960 full-frame and confidence 0.25, validation wreckage is 14/14 with 3 false positives; tent is 11/11 with 2 false positives. This small validation set supports further testing, not a claim of flight effectiveness. Recall by the individual pitch, altitude and box-size groups remains to be calculated; the grouped tables above are score distributions only.

## Subgroup recall (matched-score estimate)

Recall is the fraction of ground-truth boxes whose best same-class prediction has IoU ≥ 0.3 and confidence at least the threshold. Unlike the tables above, this subgroup estimate does not enforce one-to-one matching. Altitude bands are half-open, in metres; box size is the longest side in source pixels.

| Size / mode | Split | Class | Subgroup | n | Recall 0.25 | Recall 0.10 | Recall 0.05 | Recall 0.01 |
|---|---|---|---|---:|---:|---:|---:|---:|
| 640 / full | train | survivor | 20–25 m | 1 | 0.000 | 0.000 | 0.000 | 1.000 |
| 640 / full | train | survivor | 25–35 m | 9 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | survivor | <20 px | 16 | 0.562 | 0.938 | 0.938 | 1.000 |
| 640 / full | train | survivor | altitude other/unknown | 6 | 0.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | survivor | nadir | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | survivor | oblique | 9 | 0.222 | 0.889 | 0.889 | 1.000 |
| 640 / full | train | wreckage | 15–20 m | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | wreckage | 20–25 m | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | wreckage | 20–50 px | 22 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | wreckage | 25–35 m | 31 | 0.871 | 0.935 | 0.968 | 1.000 |
| 640 / full | train | wreckage | <20 px | 24 | 0.792 | 0.875 | 0.917 | 0.958 |
| 640 / full | train | wreckage | altitude other/unknown | 22 | 0.955 | 0.955 | 0.955 | 0.955 |
| 640 / full | train | wreckage | nadir | 17 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | wreckage | oblique | 48 | 0.896 | 0.938 | 0.958 | 0.979 |
| 640 / full | train | wreckage | ≥50 px | 19 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | tent | 15–20 m | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | tent | 20–25 m | 10 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | tent | 20–50 px | 23 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | tent | 25–35 m | 17 | 0.882 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | tent | <20 px | 7 | 0.714 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | tent | altitude other/unknown | 15 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | tent | nadir | 18 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | tent | oblique | 27 | 0.926 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | tent | ≥50 px | 15 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | supply_crate | 15–20 m | 3 | 0.667 | 0.667 | 0.667 | 0.667 |
| 640 / full | train | supply_crate | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | supply_crate | 20–50 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | supply_crate | 25–35 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | supply_crate | <20 px | 6 | 0.667 | 0.667 | 0.667 | 0.667 |
| 640 / full | train | supply_crate | altitude other/unknown | 3 | 0.333 | 0.333 | 0.333 | 0.333 |
| 640 / full | train | supply_crate | oblique | 9 | 0.667 | 0.667 | 0.667 | 0.667 |
| 640 / full | train | supply_crate | ≥50 px | 1 | 0.000 | 0.000 | 0.000 | 0.000 |
| 640 / full | train | signal_fire | 20–25 m | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | signal_fire | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | signal_fire | 25–35 m | 12 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | signal_fire | <20 px | 10 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | train | signal_fire | oblique | 16 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | survivor | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | survivor | 25–35 m | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | survivor | <20 px | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | survivor | nadir | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | survivor | oblique | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | wreckage | 15–20 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | wreckage | 20–25 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | wreckage | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | wreckage | 25–35 m | 10 | 0.700 | 0.900 | 1.000 | 1.000 |
| 640 / full | val | wreckage | <20 px | 4 | 0.250 | 0.750 | 1.000 | 1.000 |
| 640 / full | val | wreckage | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | wreckage | oblique | 11 | 0.727 | 0.909 | 1.000 | 1.000 |
| 640 / full | val | wreckage | ≥50 px | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | tent | 15–20 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | tent | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | tent | 20–50 px | 8 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | tent | 25–35 m | 9 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | tent | <20 px | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | tent | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | tent | oblique | 8 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | supply_crate | 15–20 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | supply_crate | 20–25 m | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | supply_crate | 20–50 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | supply_crate | 25–35 m | 4 | 0.750 | 0.750 | 0.750 | 0.750 |
| 640 / full | val | supply_crate | <20 px | 6 | 0.833 | 0.833 | 0.833 | 0.833 |
| 640 / full | val | supply_crate | nadir | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | supply_crate | oblique | 7 | 0.857 | 0.857 | 0.857 | 0.857 |
| 640 / full | val | signal_fire | 15–20 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | signal_fire | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | signal_fire | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | signal_fire | 25–35 m | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | signal_fire | <20 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | signal_fire | altitude other/unknown | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | signal_fire | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | signal_fire | oblique | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / full | val | signal_fire | ≥50 px | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | survivor | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | survivor | 25–35 m | 9 | 0.889 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | survivor | <20 px | 16 | 0.938 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | survivor | altitude other/unknown | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | survivor | nadir | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | survivor | oblique | 9 | 0.889 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | wreckage | 15–20 m | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | wreckage | 20–25 m | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | wreckage | 20–50 px | 22 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | wreckage | 25–35 m | 31 | 0.968 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | wreckage | <20 px | 24 | 0.917 | 0.958 | 0.958 | 0.958 |
| 640 / tiles | train | wreckage | altitude other/unknown | 22 | 0.818 | 0.818 | 0.818 | 0.818 |
| 640 / tiles | train | wreckage | nadir | 17 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | wreckage | oblique | 48 | 0.896 | 0.917 | 0.917 | 0.917 |
| 640 / tiles | train | wreckage | ≥50 px | 19 | 0.842 | 0.842 | 0.842 | 0.842 |
| 640 / tiles | train | tent | 15–20 m | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | tent | 20–25 m | 10 | 0.700 | 0.700 | 0.700 | 0.700 |
| 640 / tiles | train | tent | 20–50 px | 23 | 0.870 | 0.870 | 0.870 | 0.870 |
| 640 / tiles | train | tent | 25–35 m | 17 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | tent | <20 px | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | tent | altitude other/unknown | 15 | 0.800 | 0.800 | 0.800 | 0.800 |
| 640 / tiles | train | tent | nadir | 18 | 0.833 | 0.833 | 0.833 | 0.833 |
| 640 / tiles | train | tent | oblique | 27 | 0.889 | 0.889 | 0.889 | 0.889 |
| 640 / tiles | train | tent | ≥50 px | 15 | 0.800 | 0.800 | 0.800 | 0.800 |
| 640 / tiles | train | supply_crate | 15–20 m | 3 | 0.667 | 0.667 | 0.667 | 0.667 |
| 640 / tiles | train | supply_crate | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | supply_crate | 20–50 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | supply_crate | 25–35 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | supply_crate | <20 px | 6 | 0.833 | 0.833 | 0.833 | 0.833 |
| 640 / tiles | train | supply_crate | altitude other/unknown | 3 | 0.667 | 0.667 | 0.667 | 0.667 |
| 640 / tiles | train | supply_crate | oblique | 9 | 0.778 | 0.778 | 0.778 | 0.778 |
| 640 / tiles | train | supply_crate | ≥50 px | 1 | 0.000 | 0.000 | 0.000 | 0.000 |
| 640 / tiles | train | signal_fire | 20–25 m | 4 | 0.250 | 0.250 | 0.250 | 0.250 |
| 640 / tiles | train | signal_fire | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | signal_fire | 25–35 m | 12 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | train | signal_fire | <20 px | 10 | 0.700 | 0.700 | 0.700 | 0.700 |
| 640 / tiles | train | signal_fire | oblique | 16 | 0.812 | 0.812 | 0.812 | 0.812 |
| 640 / tiles | val | survivor | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | survivor | 25–35 m | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | survivor | <20 px | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | survivor | nadir | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | survivor | oblique | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | wreckage | 15–20 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | wreckage | 20–25 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | wreckage | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | wreckage | 25–35 m | 10 | 0.900 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | wreckage | <20 px | 4 | 0.750 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | wreckage | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | wreckage | oblique | 11 | 0.909 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | wreckage | ≥50 px | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | tent | 15–20 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | tent | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | tent | 20–50 px | 8 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | tent | 25–35 m | 9 | 0.889 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | tent | <20 px | 3 | 0.667 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | tent | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | tent | oblique | 8 | 0.875 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | supply_crate | 15–20 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | supply_crate | 20–25 m | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | supply_crate | 20–50 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | supply_crate | 25–35 m | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | supply_crate | <20 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | supply_crate | nadir | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | supply_crate | oblique | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | signal_fire | 15–20 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | signal_fire | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | signal_fire | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | signal_fire | 25–35 m | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | signal_fire | <20 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | signal_fire | altitude other/unknown | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | signal_fire | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | signal_fire | oblique | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 640 / tiles | val | signal_fire | ≥50 px | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | survivor | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | survivor | 25–35 m | 9 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | survivor | <20 px | 16 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | survivor | altitude other/unknown | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | survivor | nadir | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | survivor | oblique | 9 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | wreckage | 15–20 m | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | wreckage | 20–25 m | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | wreckage | 20–50 px | 22 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | wreckage | 25–35 m | 31 | 0.968 | 0.968 | 0.968 | 1.000 |
| 960 / full | train | wreckage | <20 px | 24 | 0.917 | 0.917 | 0.917 | 0.958 |
| 960 / full | train | wreckage | altitude other/unknown | 22 | 0.955 | 0.955 | 0.955 | 0.955 |
| 960 / full | train | wreckage | nadir | 17 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | wreckage | oblique | 48 | 0.958 | 0.958 | 0.958 | 0.979 |
| 960 / full | train | wreckage | ≥50 px | 19 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | tent | 15–20 m | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | tent | 20–25 m | 10 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | tent | 20–50 px | 23 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | tent | 25–35 m | 17 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | tent | <20 px | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | tent | altitude other/unknown | 15 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | tent | nadir | 18 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | tent | oblique | 27 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | tent | ≥50 px | 15 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | supply_crate | 15–20 m | 3 | 0.667 | 0.667 | 0.667 | 0.667 |
| 960 / full | train | supply_crate | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | supply_crate | 20–50 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | supply_crate | 25–35 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | supply_crate | <20 px | 6 | 0.833 | 0.833 | 0.833 | 1.000 |
| 960 / full | train | supply_crate | altitude other/unknown | 3 | 0.667 | 0.667 | 0.667 | 1.000 |
| 960 / full | train | supply_crate | oblique | 9 | 0.778 | 0.778 | 0.778 | 0.889 |
| 960 / full | train | supply_crate | ≥50 px | 1 | 0.000 | 0.000 | 0.000 | 0.000 |
| 960 / full | train | signal_fire | 20–25 m | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | signal_fire | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | signal_fire | 25–35 m | 12 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | signal_fire | <20 px | 10 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | train | signal_fire | oblique | 16 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | survivor | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | survivor | 25–35 m | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | survivor | <20 px | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | survivor | nadir | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | survivor | oblique | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | wreckage | 15–20 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | wreckage | 20–25 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | wreckage | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | wreckage | 25–35 m | 10 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | wreckage | <20 px | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | wreckage | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | wreckage | oblique | 11 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | wreckage | ≥50 px | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | tent | 15–20 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | tent | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | tent | 20–50 px | 8 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | tent | 25–35 m | 9 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | tent | <20 px | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | tent | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | tent | oblique | 8 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | supply_crate | 15–20 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | supply_crate | 20–25 m | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | supply_crate | 20–50 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | supply_crate | 25–35 m | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | supply_crate | <20 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | supply_crate | nadir | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | supply_crate | oblique | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | signal_fire | 15–20 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | signal_fire | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | signal_fire | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | signal_fire | 25–35 m | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | signal_fire | <20 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | signal_fire | altitude other/unknown | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | signal_fire | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | signal_fire | oblique | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / full | val | signal_fire | ≥50 px | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | survivor | 20–25 m | 1 | 0.000 | 0.000 | 1.000 | 1.000 |
| 960 / tiles | train | survivor | 25–35 m | 9 | 0.889 | 0.889 | 0.889 | 0.889 |
| 960 / tiles | train | survivor | <20 px | 16 | 0.875 | 0.875 | 0.938 | 0.938 |
| 960 / tiles | train | survivor | altitude other/unknown | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | survivor | nadir | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | survivor | oblique | 9 | 0.778 | 0.778 | 0.889 | 0.889 |
| 960 / tiles | train | wreckage | 15–20 m | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | wreckage | 20–25 m | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | wreckage | 20–50 px | 22 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | wreckage | 25–35 m | 31 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | wreckage | <20 px | 24 | 0.958 | 0.958 | 0.958 | 0.958 |
| 960 / tiles | train | wreckage | altitude other/unknown | 22 | 0.545 | 0.545 | 0.545 | 0.545 |
| 960 / tiles | train | wreckage | nadir | 17 | 0.824 | 0.824 | 0.824 | 0.824 |
| 960 / tiles | train | wreckage | oblique | 48 | 0.854 | 0.854 | 0.854 | 0.854 |
| 960 / tiles | train | wreckage | ≥50 px | 19 | 0.526 | 0.526 | 0.526 | 0.526 |
| 960 / tiles | train | tent | 15–20 m | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | tent | 20–25 m | 10 | 0.700 | 0.700 | 0.700 | 0.700 |
| 960 / tiles | train | tent | 20–50 px | 23 | 0.870 | 0.870 | 0.870 | 0.870 |
| 960 / tiles | train | tent | 25–35 m | 17 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | tent | <20 px | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | tent | altitude other/unknown | 15 | 0.600 | 0.600 | 0.600 | 0.600 |
| 960 / tiles | train | tent | nadir | 18 | 0.667 | 0.667 | 0.667 | 0.667 |
| 960 / tiles | train | tent | oblique | 27 | 0.889 | 0.889 | 0.889 | 0.889 |
| 960 / tiles | train | tent | ≥50 px | 15 | 0.600 | 0.600 | 0.600 | 0.600 |
| 960 / tiles | train | supply_crate | 15–20 m | 3 | 0.667 | 0.667 | 0.667 | 0.667 |
| 960 / tiles | train | supply_crate | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | supply_crate | 20–50 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | supply_crate | 25–35 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | supply_crate | <20 px | 6 | 0.833 | 0.833 | 0.833 | 0.833 |
| 960 / tiles | train | supply_crate | altitude other/unknown | 3 | 0.667 | 0.667 | 0.667 | 0.667 |
| 960 / tiles | train | supply_crate | oblique | 9 | 0.778 | 0.778 | 0.778 | 0.778 |
| 960 / tiles | train | supply_crate | ≥50 px | 1 | 0.000 | 0.000 | 0.000 | 0.000 |
| 960 / tiles | train | signal_fire | 20–25 m | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | signal_fire | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | signal_fire | 25–35 m | 12 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | signal_fire | <20 px | 10 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | train | signal_fire | oblique | 16 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | survivor | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | survivor | 25–35 m | 4 | 0.750 | 0.750 | 0.750 | 1.000 |
| 960 / tiles | val | survivor | <20 px | 5 | 0.800 | 0.800 | 0.800 | 1.000 |
| 960 / tiles | val | survivor | nadir | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | survivor | oblique | 3 | 0.667 | 0.667 | 0.667 | 1.000 |
| 960 / tiles | val | wreckage | 15–20 m | 2 | 0.500 | 0.500 | 1.000 | 1.000 |
| 960 / tiles | val | wreckage | 20–25 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | wreckage | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | wreckage | 25–35 m | 10 | 0.900 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | wreckage | <20 px | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | wreckage | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | wreckage | oblique | 11 | 0.818 | 0.909 | 1.000 | 1.000 |
| 960 / tiles | val | wreckage | ≥50 px | 4 | 0.500 | 0.750 | 1.000 | 1.000 |
| 960 / tiles | val | tent | 15–20 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | tent | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | tent | 20–50 px | 8 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | tent | 25–35 m | 9 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | tent | <20 px | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | tent | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | tent | oblique | 8 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | supply_crate | 15–20 m | 1 | 0.000 | 0.000 | 0.000 | 0.000 |
| 960 / tiles | val | supply_crate | 20–25 m | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | supply_crate | 20–50 px | 2 | 0.500 | 0.500 | 0.500 | 0.500 |
| 960 / tiles | val | supply_crate | 25–35 m | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | supply_crate | <20 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | supply_crate | nadir | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | supply_crate | oblique | 7 | 0.857 | 0.857 | 0.857 | 0.857 |
| 960 / tiles | val | signal_fire | 15–20 m | 2 | 0.500 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | signal_fire | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | signal_fire | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | signal_fire | 25–35 m | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | signal_fire | <20 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | signal_fire | altitude other/unknown | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | signal_fire | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | signal_fire | oblique | 6 | 0.833 | 1.000 | 1.000 | 1.000 |
| 960 / tiles | val | signal_fire | ≥50 px | 1 | 0.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | survivor | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | survivor | 25–35 m | 9 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | survivor | <20 px | 16 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | survivor | altitude other/unknown | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | survivor | nadir | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | survivor | oblique | 9 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | wreckage | 15–20 m | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | wreckage | 20–25 m | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | wreckage | 20–50 px | 22 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | wreckage | 25–35 m | 31 | 0.968 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | wreckage | <20 px | 24 | 0.917 | 0.958 | 0.958 | 0.958 |
| 1280 / full | train | wreckage | altitude other/unknown | 22 | 0.545 | 0.955 | 0.955 | 0.955 |
| 1280 / full | train | wreckage | nadir | 17 | 0.824 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | wreckage | oblique | 48 | 0.833 | 0.979 | 0.979 | 0.979 |
| 1280 / full | train | wreckage | ≥50 px | 19 | 0.526 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | tent | 15–20 m | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | tent | 20–25 m | 10 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | tent | 20–50 px | 23 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | tent | 25–35 m | 17 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | tent | <20 px | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | tent | altitude other/unknown | 15 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | tent | nadir | 18 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | tent | oblique | 27 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | tent | ≥50 px | 15 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | supply_crate | 15–20 m | 3 | 0.667 | 0.667 | 0.667 | 0.667 |
| 1280 / full | train | supply_crate | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | supply_crate | 20–50 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | supply_crate | 25–35 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | supply_crate | <20 px | 6 | 0.833 | 0.833 | 0.833 | 0.833 |
| 1280 / full | train | supply_crate | altitude other/unknown | 3 | 0.667 | 0.667 | 0.667 | 0.667 |
| 1280 / full | train | supply_crate | oblique | 9 | 0.778 | 0.778 | 0.778 | 0.778 |
| 1280 / full | train | supply_crate | ≥50 px | 1 | 0.000 | 0.000 | 0.000 | 0.000 |
| 1280 / full | train | signal_fire | 20–25 m | 4 | 0.250 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | signal_fire | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | signal_fire | 25–35 m | 12 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | signal_fire | <20 px | 10 | 0.700 | 1.000 | 1.000 | 1.000 |
| 1280 / full | train | signal_fire | oblique | 16 | 0.812 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | survivor | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | survivor | 25–35 m | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | survivor | <20 px | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | survivor | nadir | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | survivor | oblique | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | wreckage | 15–20 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | wreckage | 20–25 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | wreckage | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | wreckage | 25–35 m | 10 | 0.900 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | wreckage | <20 px | 4 | 0.750 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | wreckage | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | wreckage | oblique | 11 | 0.909 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | wreckage | ≥50 px | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | tent | 15–20 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | tent | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | tent | 20–50 px | 8 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | tent | 25–35 m | 9 | 0.889 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | tent | <20 px | 3 | 0.667 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | tent | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | tent | oblique | 8 | 0.875 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | supply_crate | 15–20 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | supply_crate | 20–25 m | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | supply_crate | 20–50 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | supply_crate | 25–35 m | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | supply_crate | <20 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | supply_crate | nadir | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | supply_crate | oblique | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | signal_fire | 15–20 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | signal_fire | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | signal_fire | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | signal_fire | 25–35 m | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | signal_fire | <20 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | signal_fire | altitude other/unknown | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | signal_fire | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | signal_fire | oblique | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / full | val | signal_fire | ≥50 px | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | train | survivor | 20–25 m | 1 | 0.000 | 0.000 | 1.000 | 1.000 |
| 1280 / tiles | train | survivor | 25–35 m | 9 | 0.889 | 0.889 | 0.889 | 0.889 |
| 1280 / tiles | train | survivor | <20 px | 16 | 0.688 | 0.875 | 0.938 | 0.938 |
| 1280 / tiles | train | survivor | altitude other/unknown | 6 | 0.500 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | train | survivor | nadir | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | train | survivor | oblique | 9 | 0.444 | 0.778 | 0.889 | 0.889 |
| 1280 / tiles | train | wreckage | 15–20 m | 7 | 0.429 | 0.571 | 0.571 | 1.000 |
| 1280 / tiles | train | wreckage | 20–25 m | 5 | 0.400 | 0.400 | 0.400 | 1.000 |
| 1280 / tiles | train | wreckage | 20–50 px | 22 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | train | wreckage | 25–35 m | 31 | 0.903 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | train | wreckage | <20 px | 24 | 0.958 | 0.958 | 0.958 | 0.958 |
| 1280 / tiles | train | wreckage | altitude other/unknown | 22 | 0.545 | 0.545 | 0.545 | 0.545 |
| 1280 / tiles | train | wreckage | nadir | 17 | 0.588 | 0.647 | 0.647 | 0.824 |
| 1280 / tiles | train | wreckage | oblique | 48 | 0.729 | 0.792 | 0.792 | 0.854 |
| 1280 / tiles | train | wreckage | ≥50 px | 19 | 0.000 | 0.211 | 0.211 | 0.526 |
| 1280 / tiles | train | tent | 15–20 m | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | train | tent | 20–25 m | 10 | 0.700 | 0.700 | 0.700 | 0.700 |
| 1280 / tiles | train | tent | 20–50 px | 23 | 0.870 | 0.870 | 0.870 | 0.870 |
| 1280 / tiles | train | tent | 25–35 m | 17 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | train | tent | <20 px | 7 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | train | tent | altitude other/unknown | 15 | 0.400 | 0.400 | 0.400 | 0.400 |
| 1280 / tiles | train | tent | nadir | 18 | 0.667 | 0.667 | 0.667 | 0.667 |
| 1280 / tiles | train | tent | oblique | 27 | 0.778 | 0.778 | 0.778 | 0.778 |
| 1280 / tiles | train | tent | ≥50 px | 15 | 0.400 | 0.400 | 0.400 | 0.400 |
| 1280 / tiles | train | supply_crate | 15–20 m | 3 | 0.000 | 0.000 | 0.000 | 0.667 |
| 1280 / tiles | train | supply_crate | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | train | supply_crate | 20–50 px | 2 | 0.000 | 0.000 | 0.000 | 1.000 |
| 1280 / tiles | train | supply_crate | 25–35 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | train | supply_crate | <20 px | 6 | 0.833 | 0.833 | 0.833 | 0.833 |
| 1280 / tiles | train | supply_crate | altitude other/unknown | 3 | 0.667 | 0.667 | 0.667 | 0.667 |
| 1280 / tiles | train | supply_crate | oblique | 9 | 0.556 | 0.556 | 0.556 | 0.778 |
| 1280 / tiles | train | supply_crate | ≥50 px | 1 | 0.000 | 0.000 | 0.000 | 0.000 |
| 1280 / tiles | train | signal_fire | 20–25 m | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | train | signal_fire | 20–50 px | 6 | 0.500 | 0.500 | 1.000 | 1.000 |
| 1280 / tiles | train | signal_fire | 25–35 m | 12 | 0.750 | 0.750 | 1.000 | 1.000 |
| 1280 / tiles | train | signal_fire | <20 px | 10 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | train | signal_fire | oblique | 16 | 0.812 | 0.812 | 1.000 | 1.000 |
| 1280 / tiles | val | survivor | 20–25 m | 1 | 0.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | survivor | 25–35 m | 4 | 0.500 | 0.500 | 0.750 | 1.000 |
| 1280 / tiles | val | survivor | <20 px | 5 | 0.400 | 0.600 | 0.800 | 1.000 |
| 1280 / tiles | val | survivor | nadir | 2 | 0.500 | 0.500 | 0.500 | 1.000 |
| 1280 / tiles | val | survivor | oblique | 3 | 0.333 | 0.667 | 1.000 | 1.000 |
| 1280 / tiles | val | wreckage | 15–20 m | 2 | 0.000 | 0.000 | 0.000 | 0.000 |
| 1280 / tiles | val | wreckage | 20–25 m | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | wreckage | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | wreckage | 25–35 m | 10 | 0.800 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | wreckage | <20 px | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | wreckage | nadir | 3 | 0.667 | 0.667 | 0.667 | 0.667 |
| 1280 / tiles | val | wreckage | oblique | 11 | 0.727 | 0.909 | 0.909 | 0.909 |
| 1280 / tiles | val | wreckage | ≥50 px | 4 | 0.000 | 0.500 | 0.500 | 0.500 |
| 1280 / tiles | val | tent | 15–20 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | tent | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | tent | 20–50 px | 8 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | tent | 25–35 m | 9 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | tent | <20 px | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | tent | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | tent | oblique | 8 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | supply_crate | 15–20 m | 1 | 0.000 | 0.000 | 0.000 | 0.000 |
| 1280 / tiles | val | supply_crate | 20–25 m | 3 | 0.667 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | supply_crate | 20–50 px | 2 | 0.000 | 0.500 | 0.500 | 0.500 |
| 1280 / tiles | val | supply_crate | 25–35 m | 4 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | supply_crate | <20 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | supply_crate | nadir | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | supply_crate | oblique | 7 | 0.714 | 0.857 | 0.857 | 0.857 |
| 1280 / tiles | val | signal_fire | 15–20 m | 2 | 0.500 | 0.500 | 0.500 | 1.000 |
| 1280 / tiles | val | signal_fire | 20–25 m | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | signal_fire | 20–50 px | 6 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | signal_fire | 25–35 m | 5 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | signal_fire | <20 px | 2 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | signal_fire | altitude other/unknown | 1 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | signal_fire | nadir | 3 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1280 / tiles | val | signal_fire | oblique | 6 | 0.833 | 0.833 | 0.833 | 1.000 |
| 1280 / tiles | val | signal_fire | ≥50 px | 1 | 0.000 | 0.000 | 0.000 | 1.000 |

## Conclusion: model vs rendering

On the 39-image validation split, at 640 pixels and confidence 0.25, wreckage recall was 11/14 (1 false positive) and tent recall was 11/11 (1 false positive). At 960 pixels these were 14/14 (3 false positives) and 11/11 (2 false positives), respectively. This supports evaluating higher resolution, but the dataset results cannot establish whether Webots rendering, camera sampling, or filtering caused the missed detections.

A preliminary validation-only calibration among the tested 960-pixel thresholds chooses 0.25 for all five classes: survivor 5/5 with 4 false positives (precision 0.556), wreckage 14/14 with 3 (0.824), tent 11/11 with 2 (0.846), crate 8/8 with 0 (1.000), and fire 9/9 with 0 (1.000). At this resolution lowering these thresholds did not improve recall on this small validation sample. This is not an authorization to change a flight configuration; real-world precision and latency remain unmeasured.

### Nadir crop size and background comparison (2026-11-28)

Six annotated validation instances (three wreckage and three tent) from four nadir images were used. For each object the annotated crop was scaled by source altitude / target altitude and the ratio of source and P1.5 focal lengths. The P1.5 default is 640×480 and 2.0 rad horizontal FOV; source altitude and FOV come from the image manifests. Target altitudes are 15, 20 and 25 m; this ground-plane approximation ignores prop height, perspective changes and occlusion. GrabCut supplies an approximate foreground mask (not a ground-truth segmentation); the original rectangle is inpainted, and the masked crop is pasted at image centre either onto that original image or onto uniform RGB (88, 111, 85). Thus compositing, missing shadows, masking errors, position, and residual scene context can affect the result. Maxima below are across three instances per class, using same-class detections with IoU ≥ 0.3 against the pasted bounding rectangle and a prediction floor of 0.001; zero means none met both criteria. Inference is at 640 or 960 on the resulting 640×480 frame. This is 72 evaluations, not 72 independent images. Raw per-instance results: `/home/azureuser/grokbot_runs/pipeline/p15_downscale_results.json`; reproduce with `/home/azureuser/uavx-dataset-generator/.venv-yolo/bin/python scripts/p15_downscale_check.py`.

| Class | Altitude | Approx. crop dimensions (px) | imgsz | Original background max | Uniform green max |
|---|---:|---|---:|---:|---:|
| wreckage | 15 m | 68–84 × 70–83 | 640 | 0.9634 | 0 |
| wreckage | 15 m | 68–84 × 70–83 | 960 | 0.9461 | 0 |
| wreckage | 20 m | 51–63 × 52–62 | 640 | 0.9290 | 0.0052 |
| wreckage | 20 m | 51–63 × 52–62 | 960 | 0.9674 | 0 |
| wreckage | 25 m | 41–50 × 42–50 | 640 | 0.9306 | 0.0022 |
| wreckage | 25 m | 41–50 × 42–50 | 960 | 0.9393 | 0 |
| tent | 15 m | 40–58 × 52–54 | 640 | 0.9638 | 0.0047 |
| tent | 15 m | 40–58 × 52–54 | 960 | 0.9579 | 0 |
| tent | 20 m | 30–43 × 39–40 | 640 | 0.9486 | 0.0114 |
| tent | 20 m | 30–43 × 39–40 | 960 | 0.9681 | 0 |
| tent | 25 m | 24–35 × 31–32 | 640 | 0.8964 | 0.1020 |
| tent | 25 m | 24–35 × 31–32 | 960 | 0.9721 | 0.0017 |

At these approximate sizes M001 can score both classes highly on the composited textured images, while its scores on uniform green are much lower. This is evidence that background or compositing matters, rather than proof that background contrast alone explains the flight misses: GrabCut and missing shadows can remove or alter recognition cues, and the samples are few. The world-fidelity finding that prop primitives and colours match the dataset makes the different ground appearance a plausible factor to investigate, not a demonstrated root cause. No flight-frame visibility, sampling, gate or filter diagnosis follows from these synthetic composites.

The `p15_detector_02`, `_03` and `_04` archives each contain eight UAV marker evidence JPEGs (and duplicated GCS copies), not a continuous raw-frame archive. Offline 640-pixel inference at 0.001 on these 24 UAV images produced maximum wreckage/tent scores of 0.0866/0.0056, 0.0771/0.0441 and 0.0786/0.0278 respectively; these are image-wide maxima, not matches to a verified prop. Their camera positions and prop visibility have not been established, so they cannot prove missed visible targets. Per-frame scores: `/home/azureuser/grokbot_runs/pipeline/p15_marker_frames_results.json`.
