"""Ekstraktor garis hitam/gelap berbasis ROI & Otsu thresholding (Pure Python + OpenCV)."""

from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np


@dataclass(frozen=True)
class LineResult:
    detected: bool
    normalized_error: float
    cx_global: Optional[int]
    cy_global: Optional[int]
    debug_image: Optional[np.ndarray]


class LineExtractor:
    def __init__(
        self,
        roi_top_ratio: float = 0.70,
        roi_bottom_ratio: float = 0.90,
        roi_left_ratio: float = 0.20,
        roi_right_ratio: float = 0.80,
    ):
        self.roi_top = roi_top_ratio
        self.roi_bottom = roi_bottom_ratio
        self.roi_left = roi_left_ratio
        self.roi_right = roi_right_ratio

    def detect(
        self,
        frame: np.ndarray,
        gray_frame: Optional[np.ndarray] = None,
        wide_roi: bool = False,
        create_debug: bool = False,
    ) -> LineResult:
        """Deteksi centroid garis dalam ROI dan kembalikan error ternormalisasi [-1.0, +1.0]."""
        h, w = frame.shape[:2]
        r_top = int(h * self.roi_top)
        r_bottom = int(h * self.roi_bottom)
        left_ratio = min(self.roi_left, 0.05) if wide_roi else self.roi_left
        right_ratio = max(self.roi_right, 0.95) if wide_roi else self.roi_right
        r_left = int(w * left_ratio)
        r_right = int(w * right_ratio)

        if gray_frame is not None:
            roi_gray = gray_frame[r_top:r_bottom, r_left:r_right]
        else:
            roi_gray = cv2.cvtColor(
                frame[r_top:r_bottom, r_left:r_right], cv2.COLOR_BGR2GRAY
            )

        blurred = cv2.GaussianBlur(roi_gray, (5, 5), 0)
        _, binary = cv2.threshold(
            blurred, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU
        )

        moments = cv2.moments(binary)
        detected = moments["m00"] > 100.0
        normalized_error = 0.0
        cx_global = None
        cy_global = int((r_top + r_bottom) / 2)
        roi_width = max(1, r_right - r_left)

        if detected:
            cx_local = int(moments["m10"] / moments["m00"])
            cx_global = r_left + cx_local
            normalized_error = (cx_local - (roi_width * 0.5)) / (roi_width * 0.5)

        debug_img = None
        if create_debug:
            debug_img = frame.copy()
            cv2.rectangle(
                debug_img, (r_left, r_top), (r_right, r_bottom), (0, 255, 0), 2
            )
            if detected and cx_global is not None:
                cv2.circle(debug_img, (cx_global, cy_global), 6, (0, 0, 255), -1)
                cv2.putText(
                    debug_img,
                    f"Err: {normalized_error:+.2f}" + (" [WIDE]" if wide_roi else ""),
                    (r_left, max(14, r_top - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 0),
                    2,
                )
            else:
                cv2.putText(
                    debug_img,
                    "LINE NOT FOUND",
                    (r_left, max(14, r_top - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 0, 255),
                    2,
                )

        return LineResult(
            detected=detected,
            normalized_error=float(normalized_error),
            cx_global=cx_global,
            cy_global=cy_global,
            debug_image=debug_img,
        )
