# LoFTR + Epipolar Pose Estimation

This small project integrates LoFTR's detector-free local feature matching with epipolar geometry to estimate the relative camera pose `(R, t)` from a pair of images.

Pipeline:
- Run LoFTR to compute semi-dense correspondences between two grayscale images.
- Robustly estimate the Essential matrix `E` with 5-point RANSAC in OpenCV.
- Recover the physically valid pose `(R, t)` using `cv2.recoverPose` (cheirality resolution inside).
- Triangulate inlier points (optional) and report cheirality statistics.

## Prerequisites
- Python 3.8+
- PyTorch (CUDA recommended for performance)
- OpenCV (`opencv-python`)
- NumPy

Install LoFTR dependencies first:
```
pip install -r LoFTR/requirements.txt
```
Then ensure OpenCV is available:
```
pip install opencv-python
```

## Weights
Download a LoFTR checkpoint (e.g., `indoor_ds.ckpt` or `outdoor_ds.ckpt`) and pass it via `--weights`.
Place it anywhere; a common location is `LoFTR/weights/`.

## Usage
```
python pose_estimation/estimate_pose_loftr.py \
  --img0 path/to/image0.jpg \
  --img1 path/to/image1.jpg \
  --weights LoFTR/weights/outdoor_ds.ckpt \
  --fx 1000 --fy 1000 --cx 640 --cy 360 \
  --resize 1280 720 \
  --confidence_thresh 0.9 --max_points 3000 \
  --ransac_thresh_px 1.0 \
  --device auto
```

### Arguments
- `--img0`, `--img1`: Paths to the two images (grayscale conversion is done automatically).
- `--weights`: Path to a LoFTR checkpoint `.ckpt` file.
- `--fx --fy --cx --cy`: Camera intrinsics in pixels (required). If you have calibration data, set these accordingly.
- `--resize W H`: Optional resize to speed up inference and stabilize matching. Omit if you want to keep original resolution.
- `--confidence_thresh`: Confidence filter for LoFTR matches (default `0.0`). Typical values: `0.8–0.95`.
- `--max_points`: Keep top-K matches by confidence after thresholding (useful for very dense pairs).
- `--ransac_thresh_px`: RANSAC threshold in pixels for `findEssentialMat` (default `1.0`). Lower for cleaner data.
- `--device`: `auto` (prefers CUDA), `cuda`, or `cpu`.

### Output
- Prints `R` (3×3), `t` (unit-length 3×1; scale is unknown from two-view geometry), inlier ratio, and cheirality stats.
- Saves a JSON summary next to `--img0` as `image0.pose_loftr.json`.

### Notes
- `t` is up-to-scale. Without additional metric info (e.g., known baseline or 3D scale), the translation magnitude cannot be recovered from two monocular images.
- `cv2.recoverPose` resolves the four-fold ambiguity using a cheirality check internally.
- If you observe low inlier ratios, consider:
  - Increasing `--confidence_thresh`.
  - Using `--resize` to reduce image size (improves LoFTR speed and sometimes robustness).
  - Adjusting `--ransac_thresh_px` according to expected reprojection noise.