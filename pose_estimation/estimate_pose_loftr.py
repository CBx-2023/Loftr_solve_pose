import os
import sys
import argparse
from pathlib import Path
import numpy as np
import cv2
import torch


def ensure_loftr_on_path(project_root: Path):
    """
    Add the LoFTR repo root to sys.path so that we can import `src.loftr`.
    Assumes the LoFTR repo lives at `<project_root>/LoFTR`.
    """
    loftr_root = project_root / "LoFTR"
    if not loftr_root.exists():
        raise FileNotFoundError(f"LoFTR repo not found at: {loftr_root}")
    if str(loftr_root) not in sys.path:
        sys.path.insert(0, str(loftr_root))


def load_image_gray(path: Path, resize: tuple | None = None):
    """
    Load an image as grayscale [H, W] uint8 and optionally resize to (W, H).
    Returns (img_gray, tensor) where tensor is torch [1,1,H,W] float32 normalized to [0,1].
    """
    img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f"Failed to read image: {path}")
    if resize is not None:
        img = cv2.resize(img, resize, interpolation=cv2.INTER_AREA)
    # to torch tensor in expected shape and range
    ten = torch.from_numpy(img).float() / 255.0
    ten = ten[None, None]  # [1,1,H,W]
    return img, ten


def parse_intrinsics_from_cli(args) -> np.ndarray:
    """
    Build camera intrinsics matrix K from CLI args (fx, fy, cx, cy).
    Returns K as 3x3 float64.
    """
    fx, fy, cx, cy = args.fx, args.fy, args.cx, args.cy
    if None in [fx, fy, cx, cy]:
        raise ValueError("Camera intrinsics must be provided via --fx --fy --cx --cy.")
    K = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
    return K


def normalize_points(pts: np.ndarray, K: np.ndarray) -> np.ndarray:
    """Normalize pixel coordinates to camera coordinates using K^{-1} [u,v,1]^T."""
    assert pts.shape[1] == 2
    ones = np.ones((pts.shape[0], 1), dtype=np.float64)
    hom = np.hstack([pts.astype(np.float64), ones])  # Nx3
    Kinv = np.linalg.inv(K)
    norm = (Kinv @ hom.T).T  # Nx3
    return norm[:, :2] / norm[:, 2:3]


def estimate_pose_with_ransac(pts0: np.ndarray, pts1: np.ndarray, K: np.ndarray, thresh_px: float = 1.0, prob: float = 0.999):
    """
    Estimate Essential matrix with RANSAC (5-point), then recover pose (R,t).
    Returns dict with E, R, t, inlier_mask, inlier_ratio.
    """
    if pts0.shape[0] < 5:
        raise ValueError("Need at least 5 correspondences for 5-point RANSAC.")
    # OpenCV expects float
    pts0 = pts0.astype(np.float64)
    pts1 = pts1.astype(np.float64)

    E, mask_E = cv2.findEssentialMat(pts0, pts1, K, method=cv2.RANSAC, prob=prob, threshold=thresh_px)
    if E is None:
        raise RuntimeError("cv2.findEssentialMat failed to estimate E.")

    # recoverPose chooses the correct cheirality internally
    _retval, R, t, mask_pose = cv2.recoverPose(E, pts0, pts1, K)
    # prefer mask from recoverPose if available
    inlier_mask = mask_pose if mask_pose is not None else mask_E
    inlier_mask = inlier_mask.ravel().astype(bool)
    inlier_ratio = float(inlier_mask.sum()) / float(len(inlier_mask))

    # Normalize t to unit length (scale is unknown)
    t = t.reshape(3, 1)
    t_norm = np.linalg.norm(t)
    if t_norm > 0:
        t = t / t_norm

    return {
        'E': E,
        'R': R,
        't': t,
        'inlier_mask': inlier_mask,
        'inlier_ratio': inlier_ratio,
    }


def triangulate_and_cheirality(R: np.ndarray, t: np.ndarray, K: np.ndarray, pts0: np.ndarray, pts1: np.ndarray, inlier_mask: np.ndarray):
    """
    Triangulate inlier correspondences and compute cheirality stats (points in front of both cameras).
    Returns dict with counts and fraction.
    """
    # Use normalized coordinates and canonical projection matrices
    pts0_n = normalize_points(pts0[inlier_mask], K)
    pts1_n = normalize_points(pts1[inlier_mask], K)

    P1 = np.hstack([np.eye(3), np.zeros((3, 1))])
    P2 = np.hstack([R, t])

    # cv2.triangulatePoints expects 2xN arrays of points
    X_h = cv2.triangulatePoints(P1, P2, pts0_n.T, pts1_n.T)  # 4xN
    X = (X_h[:3] / X_h[3]).T  # Nx3

    # Depth in cam1: Z1
    Z1 = X[:, 2]
    # Depth in cam2: Z2 of R*X + t
    X2 = (R @ X.T + t).T
    Z2 = X2[:, 2]

    both_front = (Z1 > 0) & (Z2 > 0)
    total = X.shape[0]
    cheirality_ok = int(both_front.sum())
    frac = float(cheirality_ok) / float(total) if total > 0 else 0.0
    return {
        'triangulated_points': X,
        'cheirality_ok': cheirality_ok,
        'triangulated_total': total,
        'cheirality_fraction': frac,
    }


def main():
    parser = argparse.ArgumentParser(
        description="Estimate relative pose (R,t) from two images using LoFTR + Epipolar Geometry",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument('--img0', type=str, required=True, help='Path to the first image.')
    parser.add_argument('--img1', type=str, required=True, help='Path to the second image.')
    parser.add_argument('--weights', type=str, required=True, help='Path to LoFTR checkpoint (.ckpt).')
    parser.add_argument('--fx', type=float, required=True, help='Camera fx (pixels).')
    parser.add_argument('--fy', type=float, required=True, help='Camera fy (pixels).')
    parser.add_argument('--cx', type=float, required=True, help='Camera principal point cx (pixels).')
    parser.add_argument('--cy', type=float, required=True, help='Camera principal point cy (pixels).')
    parser.add_argument('--resize', type=int, nargs=2, default=None, help='Resize images to (W H) before matching.')
    parser.add_argument('--confidence_thresh', type=float, default=0.0, help='Filter LoFTR matches by confidence >= thresh.')
    parser.add_argument('--max_points', type=int, default=None, help='Keep top-K matches by confidence (after threshold).')
    parser.add_argument('--ransac_thresh_px', type=float, default=1.0, help='RANSAC threshold in pixels for Essential matrix.')
    parser.add_argument('--prob', type=float, default=0.999, help='RANSAC success probability.')
    parser.add_argument('--device', type=str, default='auto', choices=['auto', 'cuda', 'cpu'], help='Device to run LoFTR.')

    args = parser.parse_args()

    project_root = Path(__file__).resolve().parents[1]
    ensure_loftr_on_path(project_root)

    # Import after path is set
    from src.loftr import LoFTR, default_cfg

    # Device selection
    if args.device == 'auto':
        device = 'cuda' if torch.cuda.is_available() else 'cpu'
    else:
        device = args.device

    # Load images
    img0_path = Path(args.img0)
    img1_path = Path(args.img1)
    resize = tuple(args.resize) if args.resize is not None else None
    img0, ten0 = load_image_gray(img0_path, resize)
    img1, ten1 = load_image_gray(img1_path, resize)

    # Initialize LoFTR matcher
    matcher = LoFTR(config=default_cfg)
    ckpt = torch.load(args.weights, map_location=device)
    state_dict = ckpt['state_dict'] if 'state_dict' in ckpt else ckpt
    matcher.load_state_dict(state_dict)
    matcher = matcher.eval().to(device)

    # Run matching
    batch = {'image0': ten0.to(device), 'image1': ten1.to(device)}
    with torch.no_grad():
        matcher(batch)

    mkpts0 = batch['mkpts0_f'].detach().cpu().numpy()
    mkpts1 = batch['mkpts1_f'].detach().cpu().numpy()
    mconf = batch['mconf'].detach().cpu().numpy()

    # Confidence filtering and top-K
    keep = np.ones(len(mconf), dtype=bool)
    if args.confidence_thresh > 0.0:
        keep &= (mconf >= args.confidence_thresh)
    mkpts0 = mkpts0[keep]
    mkpts1 = mkpts1[keep]
    mconf = mconf[keep]

    if args.max_points is not None and len(mconf) > args.max_points:
        order = np.argsort(-mconf)  # descending
        order = order[:args.max_points]
        mkpts0 = mkpts0[order]
        mkpts1 = mkpts1[order]
        mconf = mconf[order]

    print(f"Total matches: {len(batch['mconf'])}; after filtering: {len(mconf)}")
    if len(mkpts0) < 5:
        raise RuntimeError("Not enough matches after filtering. Need at least 5.")

    # Camera intrinsics
    K = parse_intrinsics_from_cli(args)

    # Estimate pose via RANSAC 5-point and recoverPose
    pose = estimate_pose_with_ransac(mkpts0, mkpts1, K, thresh_px=args.ransac_thresh_px, prob=args.prob)
    R = pose['R']
    t = pose['t']
    inlier_mask = pose['inlier_mask']
    inlier_ratio = pose['inlier_ratio']

    print("\n== Pose Estimation Results ==")
    print(f"Inlier ratio: {inlier_ratio:.3f} ({inlier_mask.sum()}/{len(inlier_mask)})")
    print("R (3x3):")
    print(R)
    print("t (unit, 3x1, scale unknown):")
    print(t.reshape(3))

    # Cheirality check via triangulation (informational)
    tri = triangulate_and_cheirality(R, t, K, mkpts0, mkpts1, inlier_mask)
    print(f"Cheirality ok points: {tri['cheirality_ok']}/{tri['triangulated_total']} ({tri['cheirality_fraction']:.3f})")

    # Optionally, save results to a JSON file next to image0
    try:
        import json
        out = {
            'R': R.tolist(),
            't_unit': t.reshape(3).tolist(),
            'inlier_ratio': inlier_ratio,
            'cheirality_fraction': tri['cheirality_fraction'],
            'num_inliers': int(inlier_mask.sum()),
            'num_matches_used': int(len(mkpts0)),
        }
        out_path = img0_path.with_suffix('.pose_loftr.json')
        with open(out_path, 'w', encoding='utf-8') as f:
            json.dump(out, f, indent=2)
        print(f"Saved pose results: {out_path}")
    except Exception as e:
        print(f"Skipping JSON save due to error: {e}")


if __name__ == '__main__':
    torch.set_grad_enabled(False)
    main()