"""Overlay rendering (FR-06): yellow centreline + Wheel/Speed text on the FPV frame."""

from __future__ import annotations

import cv2
import numpy as np

YELLOW = (0, 255, 255)   # BGR
CYAN = (255, 255, 0)
RED = (0, 0, 255)
WHITE = (255, 255, 255)
BLACK = (0, 0, 0)


def _text(img, s, org, scale, color=WHITE, th=2):
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, scale, BLACK, th + 3, cv2.LINE_AA)
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, th, cv2.LINE_AA)


def draw_overlay(image: np.ndarray, center_px: np.ndarray, wheel_pct: float, speed_pct: float,
                 confidence: float, valid: bool, left_px: np.ndarray | None = None,
                 right_px: np.ndarray | None = None, target_px: tuple[float, float] | None = None,
                 info: str = "", show_boundaries: bool = True) -> np.ndarray:
    out = image.copy()
    h, w = out.shape[:2]
    s = w / 1920.0
    if show_boundaries:
        for pts in (left_px, right_px):
            if pts is not None and len(pts):
                for u, v in pts[::2]:
                    cv2.circle(out, (int(u), int(v)), max(2, int(4 * s)), CYAN, -1, cv2.LINE_AA)
    if len(center_px) >= 2:
        poly = np.round(center_px).astype(np.int32).reshape(-1, 1, 2)
        color = YELLOW if valid else (0, 140, 255)
        cv2.polylines(out, [poly], False, color, max(3, int(10 * s)), cv2.LINE_AA)
    if target_px is not None and all(np.isfinite(target_px)):
        cv2.circle(out, (int(target_px[0]), int(target_px[1])), max(5, int(16 * s)), RED, max(2, int(4 * s)), cv2.LINE_AA)
    _text(out, f"Wheel: {wheel_pct:5.1f}%", (int(30 * s), int(70 * s)), 2.0 * s, WHITE, max(2, int(4 * s)))
    _text(out, f"Speed: {speed_pct:5.1f}%", (int(30 * s), int(140 * s)), 2.0 * s, WHITE, max(2, int(4 * s)))
    # confidence bar
    x0, y0, bw, bh = int(30 * s), int(170 * s), int(300 * s), int(22 * s)
    cv2.rectangle(out, (x0, y0), (x0 + bw, y0 + bh), BLACK, -1)
    col = (0, 200, 0) if confidence >= 0.5 else ((0, 200, 255) if confidence >= 0.25 else RED)
    cv2.rectangle(out, (x0, y0), (x0 + int(bw * max(0.0, min(1.0, confidence))), y0 + bh), col, -1)
    _text(out, f"conf {confidence:.2f}", (x0 + bw + int(10 * s), y0 + bh - 2), 0.8 * s * 1.4, WHITE, max(1, int(2 * s)))
    if info:
        _text(out, info, (int(30 * s), h - int(30 * s)), 0.9 * s * 1.4, WHITE, max(1, int(2 * s)))
    return out
