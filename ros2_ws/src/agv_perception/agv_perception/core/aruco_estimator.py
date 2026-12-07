"""Detektor marker ArUco & estimator jarak 3D + offset lateral (Pure Python + OpenCV)."""

from dataclasses import dataclass
from typing import List, Optional, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class MarkerDetection:
    marker_id: int
    distance_m: float
    lateral_offset_m: float
    pose_valid: bool


class ArucoEstimator:
    def __init__(
        self,
        dictionary_id: int = 0,
        marker_length_m: float = 0.10,
        camera_matrix: Optional[np.ndarray] = None,
        distortion_coeffs: Optional[np.ndarray] = None,
    ):
        if not hasattr(cv2, "aruco"):
            raise RuntimeError(
                "cv2.aruco tidak ditemukan. Pastikan opencv-contrib terinstal."
            )
        self.aruco = cv2.aruco
        self.marker_length = float(marker_length_m)
        self.camera_matrix = camera_matrix
        self.distortion = distortion_coeffs
        self.dictionary = self.aruco.getPredefinedDictionary(int(dictionary_id))

        if hasattr(self.aruco, "ArucoDetector"):
            self.detector_params = self.aruco.DetectorParameters()
            self.detector = self.aruco.ArucoDetector(
                self.dictionary, self.detector_params
            )
        else:
            self.detector_params = self.aruco.DetectorParameters_create()
            self.detector = None

    def detect(
        self,
        frame: np.ndarray,
        gray_frame: Optional[np.ndarray] = None,
        create_debug: bool = False,
    ) -> Tuple[List[MarkerDetection], Optional[np.ndarray]]:
        gray = (
            gray_frame
            if gray_frame is not None
            else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        )
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = self.aruco.detectMarkers(
                gray, self.dictionary, parameters=self.detector_params
            )

        debug_img = frame.copy() if create_debug else None
        detections: List[MarkerDetection] = []

        if ids is None or len(ids) == 0:
            return detections, debug_img

        flat_ids = ids.flatten()
        if debug_img is not None:
            self.aruco.drawDetectedMarkers(debug_img, corners, ids)

        for i, marker_id in enumerate(flat_ids):
            marker_corners = corners[i][0]
            if self.camera_matrix is not None:
                dist_coeffs = (
                    self.distortion
                    if self.distortion is not None
                    else np.zeros((1, 5), dtype=np.float64)
                )
                rvecs, tvecs, _ = self.aruco.estimatePoseSingleMarkers(
                    [corners[i]],
                    self.marker_length,
                    self.camera_matrix,
                    dist_coeffs,
                )
                offset_x = float(tvecs[0][0][0])
                dist_z = float(tvecs[0][0][2])
                pose_valid = True
                if debug_img is not None:
                    cv2.drawFrameAxes(
                        debug_img,
                        self.camera_matrix,
                        dist_coeffs,
                        rvecs[0],
                        tvecs[0],
                        self.marker_length * 0.5,
                    )
            else:
                pixel_w = float(np.linalg.norm(marker_corners[0] - marker_corners[1]))
                dist_z = (500.0 * self.marker_length) / max(1.0, pixel_w)
                offset_x = 0.0
                pose_valid = False

            detections.append(
                MarkerDetection(
                    marker_id=int(marker_id),
                    distance_m=dist_z,
                    lateral_offset_m=offset_x,
                    pose_valid=pose_valid,
                )
            )

            if debug_img is not None:
                c = marker_corners[0]
                cv2.putText(
                    debug_img,
                    f"ID:{marker_id} Z:{dist_z:.2f}m X:{offset_x:+.2f}m",
                    (int(c[0]), max(14, int(c[1]) - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 255),
                    2,
                )

        return detections, debug_img
