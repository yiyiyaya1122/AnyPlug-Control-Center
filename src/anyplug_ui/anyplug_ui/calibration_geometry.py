"""Circle-grid pose estimation and OpenCV hand–eye calibration."""
from dataclasses import dataclass

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


METHODS = {
    "TSAI": cv2.CALIB_HAND_EYE_TSAI,
    "PARK": cv2.CALIB_HAND_EYE_PARK,
    "HORAUD": cv2.CALIB_HAND_EYE_HORAUD,
    "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS,
}


def transform(rotation, translation):
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = translation
    return result


def dobot_pose(values):
    """Convert normalized XYZ metres and controller RX/RY/RZ degrees to SE(3)."""
    values = np.asarray(values, dtype=float)
    if values.shape != (6,) or not np.isfinite(values).all():
        raise ValueError("Dobot pose must contain six finite values")
    return transform(Rotation.from_euler("xyz", values[3:], degrees=True).as_matrix(), values[:3])


@dataclass(frozen=True)
class CircleGrid:
    cols: int = 4
    rows: int = 5
    spacing_m: float = 0.020
    asymmetric: bool = True

    def object_points(self):
        row, col = np.indices((self.rows, self.cols))
        x = 2 * col + row % 2 if self.asymmetric else col
        return np.float32(np.column_stack((x.ravel(), row.ravel(), np.zeros(row.size))) * self.spacing_m)

    def estimate(self, bgr, K, D):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        size = (self.cols, self.rows)
        flags = cv2.CALIB_CB_ASYMMETRIC_GRID if self.asymmetric else cv2.CALIB_CB_SYMMETRIC_GRID
        finder = cv2.SimpleBlobDetector_Params()
        finder.filterByArea = True
        finder.minArea = 20
        finder.maxArea = max(50, gray.size * 0.04)
        finder.filterByInertia = True
        finder.minInertiaRatio = 0.12
        finder.filterByConvexity = True
        finder.minConvexity = 0.7
        finder.filterByCircularity = False
        finder.filterByColor = True
        finder.blobColor = 0
        blobs = cv2.SimpleBlobDetector_create(finder)
        centers = None
        for image in (gray, cv2.bitwise_not(gray)):
            if centers is not None:
                break
            for algorithm in (flags, flags | cv2.CALIB_CB_CLUSTERING):
                found, candidates = cv2.findCirclesGrid(image, size, flags=algorithm, blobDetector=blobs)
                if found:
                    centers = candidates
                    break
        if centers is None:
            kind = "asymmetric" if self.asymmetric else "symmetric"
            raise ValueError(f"{self.cols} × {self.rows} {kind} circle grid not detected. "
                             "Check the selected board geometry, visibility and lighting.")
        points = self.object_points()
        ok, rvec, tvec = cv2.solvePnP(points, centers, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok or not np.isfinite(rvec).all() or not np.isfinite(tvec).all() or tvec[2, 0] <= 0:
            raise ValueError("Circle grid pose could not be estimated")
        projected, _ = cv2.projectPoints(points, rvec, tvec, K, D)
        rms = float(np.sqrt(np.mean(np.sum((centers - projected) ** 2, axis=2))))
        return transform(cv2.Rodrigues(rvec)[0], tvec.ravel()), centers, rms


def _check_rotation_diversity(poses):
    rotations = Rotation.from_matrix(poses[:, :3, :3])
    relative = (rotations[0].inv() * rotations).as_rotvec()
    spreads = np.linalg.svd(relative, compute_uv=False)
    if spreads[1] < np.deg2rad(8):
        raise ValueError("Collect wrist orientations spanning at least two rotation axes")


def _errors(estimates):
    positions = estimates[:, :3, 3]
    rotations = Rotation.from_matrix(estimates[:, :3, :3])
    distance = 1000 * np.linalg.norm(positions - positions.mean(axis=0), axis=1)
    angle = np.degrees((rotations.mean().inv() * rotations).magnitude())
    return {
        "translation_error_mm": {"mean": float(distance.mean()), "max": float(distance.max())},
        "rotation_error_deg": {"mean": float(angle.mean()), "max": float(angle.max())},
    }


def solve(samples, mode):
    base_tcp = np.asarray([sample["T_base_tcp"] for sample in samples])
    camera_target = np.asarray([sample["T_camera_target"] for sample in samples])
    _check_rotation_diversity(base_tcp)
    eye_in_hand = mode == "eye-in-hand"
    robot = base_tcp if eye_in_hand else np.linalg.inv(base_tcp)
    key = "T_tcp_camera" if eye_in_hand else "T_base_camera"
    methods = {}
    for name, method in METHODS.items():
        try:
            rotation, translation = cv2.calibrateHandEye(
                robot[:, :3, :3], robot[:, :3, 3], camera_target[:, :3, :3], camera_target[:, :3, 3],
                method=method,
            )
        except cv2.error:
            continue
        if (not np.isfinite(rotation).all() or not np.isfinite(translation).all()
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
                or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-5)
                or np.linalg.norm(translation) > 5):
            continue
        result = transform(rotation, translation.ravel())
        methods[name] = {key: result.tolist(), "validation": _errors(robot @ result @ camera_target)}
    if not methods:
        raise ValueError("Hand–eye solvers did not produce a valid transform. Review the samples.")
    best = min(methods, key=lambda name: (
        methods[name]["validation"]["translation_error_mm"]["mean"],
        methods[name]["validation"]["rotation_error_deg"]["mean"],
    ))
    return {"result_transform": key, "recommended_method": best, "methods": methods}
