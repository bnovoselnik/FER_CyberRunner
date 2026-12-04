#!/usr/bin/env python3
"""Guided calibration of a single TechNexion camera with a flat chessboard."""

import argparse
from dataclasses import dataclass
from datetime import datetime
import math
from pathlib import Path
import tempfile
import time
import tkinter as tk
from tkinter import ttk

import cv2 as cv
import numpy as np
from PIL import Image, ImageTk


@dataclass(frozen=True)
class Pose:
    title: str
    x: float = .50
    y: float = .50
    width: tuple = (.23, .42)  # Width of the inner grid / image width.
    near_edge: str = ""


TRAIN = (
    Pose("Hold the board flat in the center."),
    Pose("Bring the board closer so it fills the center of the frame.", width=(.46, .65)),
    Pose("Move the board away and keep it in the center.", width=(.16, .22)),
    Pose("Move the board to the upper left.", .23, .28, (.18, .32)),
    Pose("Move the board to the lower right.", .77, .72, (.18, .32)),
    Pose("Move the board to the upper right.", .77, .28, (.18, .32)),
    Pose("Move the board to the lower left.", .23, .72, (.18, .32)),
    Pose("Return the board to the center and tilt its left edge toward the lens.", near_edge="left"),
    Pose("Now tilt the right edge toward the lens.", near_edge="right"),
    Pose("Tilt the board so the top edge is closer to the lens.", near_edge="top"),
    Pose("Now tilt the bottom edge toward the lens.", near_edge="bottom"),
    Pose("Bring the board closer and move it slightly to the left.", .38, .5, (.43, .58)),
)
CHECK = (
    Pose("Check the left part of the frame with a new capture.", .22, .50),
    Pose("Move the board along the top edge, slightly to the right.", .57, .25, (.18, .32)),
    Pose("Move the board along the right edge and tilt the board's right edge closer.", .76, .52, near_edge="right"),
    Pose("Lower the board and tilt the board's bottom edge closer.", .48, .72, near_edge="bottom"),
)
FIT_LIMIT, CHECK_LIMIT, WORST_LIMIT = 1.0, 1.0, 1.5  # RMS pixels at capture resolution
HOLD = .8


def default_device():
    for node in sorted(Path("/sys/class/video4linux").glob("video*")):
        if ((node / "name").read_text().strip().startswith("VCS-AR0234-C")
                and (node / "index").read_text().strip() == "0"):
            return "/dev/" + node.name
    return "/dev/video0"


def open_camera(device, size):
    cap = cv.VideoCapture(device, cv.CAP_V4L2)
    try:
        if not cap.isOpened():
            raise ValueError(f"Cannot open {device}. Check the USB connection and close other programs using the camera.")
        cap.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv.CAP_PROP_FRAME_WIDTH, size[0])
        cap.set(cv.CAP_PROP_FRAME_HEIGHT, size[1])
        cap.set(cv.CAP_PROP_FPS, 60)
        cap.set(cv.CAP_PROP_BUFFERSIZE, 1)
        ok, frame = cap.read()
        if not ok:
            raise ValueError("The camera is not sending images. Check the USB connection and the selected --device.")
        actual = frame.shape[1::-1]
        if actual != size:
            raise ValueError(f"Requested {size[0]} × {size[1]}, got {actual[0]} × {actual[1]}. Check the camera mode.")
        return cap
    except Exception:
        cap.release()
        raise


def detect(frame, board):
    gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
    h, w = gray.shape
    scale = min(1., 960 / w)
    preview = cv.resize(gray, None, fx=scale, fy=scale, interpolation=cv.INTER_AREA)
    found, points = cv.findChessboardCornersSB(preview, board)
    if not found:
        return None, None
    points[:, 0, 0] *= w / preview.shape[1]
    points[:, 0, 1] *= h / preview.shape[0]
    points = cv.cornerSubPix(gray, points, (5, 5), (-1, -1), (cv.TERM_CRITERIA_EPS | cv.TERM_CRITERIA_COUNT, 25, .02))
    blur = max(cv.estimateChessboardSharpness(gray, board, points, vertical=v)[0][0] for v in (False, True))
    return points.reshape(-1, 2), blur


def pose_hint(points, blur, board, size, target):
    """Return one actionable correction, or an empty string when ready."""
    if points is None:
        return "Show the whole chessboard including its white border. Check the number of inner corners."
    grid = points.reshape(board[1], board[0], 2)
    # Extrapolate one square beyond the outermost intersections on each side.
    for corner, row_neighbor, col_neighbor in (
        (grid[0, 0], grid[1, 0], grid[0, 1]), (grid[-1, 0], grid[-2, 0], grid[-1, 1]),
        (grid[0, -1], grid[1, -1], grid[0, -2]), (grid[-1, -1], grid[-2, -1], grid[-1, -2]),
    ):
        outer = (3 * corner - row_neighbor - col_neighbor) / size
        if np.any(outer < .005) or np.any(outer > .995):
            return "The board's edge is leaving the frame. Move it slightly away or toward the center."

    quad = grid[[0, 0, -1, -1], [0, -1, -1, 0]]
    # Keep rows roughly horizontal so that 'left edge' means screen left.
    row = quad[1] - quad[0]
    if abs(row[1]) > .55 * abs(row[0]):
        return "Rotate the board within the image plane so the rows are roughly horizontal."
    center = points.mean(axis=0) / size
    if abs(center[0] - target.x) > .075 or abs(center[1] - target.y) > .075:
        return "Move the center of the grid into the marked box in the image."
    width = np.ptp(points[:, 0]) / size[0]
    if width < target.width[0]:
        return "Bring the board closer to the lens."
    if width > target.width[1]:
        return "Move the board away from the lens."
    if target.near_edge:
        # Parallel opposing edges appear different in length under perspective.
        horizontal = target.near_edge in ("top", "bottom")
        a, b = (quad[[0, 1]], quad[[3, 2]]) if horizontal else (quad[[0, 3]], quad[[1, 2]])
        axis = 1 if horizontal else 0
        if a[:, axis].mean() > b[:, axis].mean():
            a, b = b, a
        if target.near_edge in ("bottom", "right"):
            a, b = b, a
        if np.linalg.norm(a[1] - a[0]) < 1.09 * np.linalg.norm(b[1] - b[0]):
            return f"Tilt the {target.near_edge} edge a little closer. Keep the grid center in the box."
    if not math.isfinite(blur) or blur > 4.0:
        return "The corners are blurry. Hold the board still, check the focus or add light."
    return ""


def object_grid(board, square_mm):
    points = np.zeros((board[0] * board[1], 3), np.float32)
    points[:, :2] = np.mgrid[:board[0], :board[1]].T.reshape(-1, 2) * square_mm
    return points


def fit(obj, images, size):
    # A centered, wide-angle starting guess avoids a poor planar initialization
    # on this lens. All four intrinsics and the five distortion terms remain free.
    w, h = size
    initial = np.array([[.6 * w, 0, w / 2], [0, .6 * w, h / 2], [0, 0, 1]])
    rms, matrix, dist, _, _ = cv.calibrateCamera(
        [obj] * len(images), images, size, initial, None, flags=cv.CALIB_USE_INTRINSIC_GUESS,
        criteria=(cv.TERM_CRITERIA_COUNT | cv.TERM_CRITERIA_EPS, 100, 1e-8))
    if not (np.isfinite(rms) and np.isfinite(matrix).all() and np.isfinite(dist).all()
            and matrix[0, 0] > 0 and matrix[1, 1] > 0
            and 0 < matrix[0, 2] < size[0] and 0 < matrix[1, 2] < size[1]):
        raise ValueError("The lens estimate is not plausible. Repeat the capture with a flat board and clear tilts.")
    return rms, matrix, dist


def validation_rms(obj, points, matrix, dist, board):
    # Estimate only the new board pose, using alternate intersections. Score
    # the remaining intersections, which did not participate in either fit.
    rows, cols = np.indices((board[1], board[0]))
    mask = ((rows + cols) % 2 == 0).ravel()
    ok, rvec, tvec = cv.solvePnP(obj[mask], points[mask], matrix, dist)
    if not ok or tvec[2, 0] <= 0:
        raise ValueError("Could not determine the pose of the validation board. Check that it is flat and repeat the capture.")
    predicted = cv.projectPoints(obj[~mask], rvec, tvec, matrix, dist)[0].reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum((points[~mask] - predicted) ** 2, axis=1))))


def save_result(base, size, board, square_mm, model, errors):
    rms, matrix, dist = model
    base.mkdir(parents=True, exist_ok=True)
    folder = Path(tempfile.mkdtemp(prefix=datetime.now().strftime("%Y%m%d-%H%M%S-"), dir=base))
    xml = cv.FileStorage(str(folder / "calibration.xml"), cv.FILE_STORAGE_WRITE)
    if not xml.isOpened():
        raise OSError("Cannot write calibration.xml.")
    try:
        for name, value in (
            ("cameraMatrix", matrix), ("dist_coeffs", dist), ("image_width", size[0]), ("image_height", size[1]),
            ("board_columns", board[0]), ("board_rows", board[1]), ("square_mm", square_mm),
            ("training_views", len(TRAIN)), ("training_rms_px", rms),
            ("validation_rms_per_view_px", np.array(errors)), ("validation_rms_px", float(np.sqrt(np.mean(np.square(errors))))),
        ):
            xml.write(name, value)
    finally:
        xml.release()
    rows = [size, (matrix[0, 0], matrix[1, 1]), (matrix[0, 2], matrix[1, 2]), dist.ravel()]
    (folder / "calib_results_cyberrunner.txt").write_text(
        "".join(" ".join(f"{n:.17g}" for n in row) + "\n" for row in rows), encoding="utf-8")
    return folder


class Guide:
    def __init__(self, root, cap, args, size):
        self.root, self.cap, self.args, self.size = root, cap, args, size
        self.board = (args.cols, args.rows)
        self.obj = object_grid(self.board, args.square_mm)
        root.title("TechNexion · Camera calibration")
        self.preview_width = min(960, root.winfo_screenwidth() - 70,
                                 int(max(240, root.winfo_screenheight() - 320) * size[0] / size[1]))
        self.preview_size = (self.preview_width, round(self.preview_width * size[1] / size[0]))
        pane = ttk.Frame(root, padding=12)
        pane.pack(fill="both", expand=True)
        self.stage = ttk.Label(pane)
        self.stage.pack(anchor="w")
        self.title = ttk.Label(pane, font=("TkDefaultFont", 14, "bold"), wraplength=self.preview_width)
        self.title.pack(anchor="w", pady=4)
        self.image = ttk.Label(pane)
        self.image.pack()
        self.status = ttk.Label(pane, wraplength=self.preview_width)
        self.status.pack(anchor="w", pady=5)
        self.bar = ttk.Progressbar(pane, maximum=len(TRAIN) + len(CHECK))
        self.bar.pack(fill="x", pady=4)
        controls = ttk.Frame(pane)
        controls.pack(fill="x")
        self.action = ttk.Button(controls, text="Start", command=self.start)
        self.action.pack(side="left")
        ttk.Button(controls, text="Close", command=root.destroy).pack(side="right")
        self.phase = "intro"
        self.stage.config(text=f"{args.device}   ·   {size[0]} × {size[1]}   ·   {cap.get(cv.CAP_PROP_FPS):g} fps")
        self.title.config(text=f"Prepare a flat board with {args.cols} × {args.rows} inner corners.")
        self.status.config(text=f"That is {args.cols + 1} × {args.rows + 1} squares with {args.square_mm:g} mm sides. "
                                "Check the size, fix the paper to a flat backing and set the focus for the working distance. "
                                "Keep the same focus until the end. Each pose is captured automatically.")
        root.after(10, self.tick)

    def start(self):
        self.phase = "train"
        self.samples, self.errors = [], []
        self.anchor, self.still_frames = None, 0
        self.action.config(state="disabled")
        self.status.config(text="Show the board as instructed.")
        self.show_target()

    def show_target(self):
        check = self.phase == "check"
        poses, i = (CHECK, len(self.errors)) if check else (TRAIN, len(self.samples))
        self.target = poses[i]
        stage = "2/2 · Independent validation" if check else "1/2 · Calibration"
        self.stage.config(text=f"{stage}   ·   Pose {i + 1} of {len(poses)}")
        self.title.config(text=self.target.title)
        self.bar["value"] = len(self.samples) + len(self.errors)

    def display(self, frame):
        rgb = cv.cvtColor(frame, cv.COLOR_BGR2RGB)
        self.photo = ImageTk.PhotoImage(Image.fromarray(rgb))
        self.image.config(image=self.photo)

    def end(self, title, detail, success=False):
        self.phase = "done"
        self.stage.config(text="Finished" if success else "Procedure stopped")
        self.title.config(text=title)
        self.status.config(text=detail)
        self.action.config(text="Repeat procedure", state="normal")
        print(title, detail, sep="\n", flush=True)

    def accepted(self, points):
        self.anchor, self.still_frames = None, 0
        if self.phase == "train":
            self.samples.append(points)
            if len(self.samples) == len(TRAIN):
                self.model = fit(self.obj, self.samples, self.size)
                self.phase = "check"
        else:
            self.errors.append(validation_rms(self.obj, points, *self.model[1:], self.board))
            if len(self.errors) == len(CHECK):
                self.finish()
                return
        self.show_target()
        self.status.config(text="Pose captured. Follow the new instruction.")

    def finish(self):
        overall = float(np.sqrt(np.mean(np.square(self.errors))))
        worst = int(np.argmax(self.errors))
        rms = self.model[0]
        self.bar["value"] = len(TRAIN) + len(CHECK)
        scores = (f"Calibration RMS {rms:.2f} px (limit {FIT_LIMIT:g}) · "
                  f"validation {overall:.2f} px (limit {CHECK_LIMIT:g}) · "
                  f"worst pose #{worst + 1}: {self.errors[worst]:.2f} px (limit {WORST_LIMIT:g}).")
        if not (rms <= FIT_LIMIT and overall <= CHECK_LIMIT and max(self.errors) <= WORST_LIMIT):
            self.end("Repeat the calibration — validation failed.", scores + " Steady the board, check the focus "
                     "and light the area of the worst pose in particular.")
            return
        folder = save_result(self.args.output, self.size, self.board, self.args.square_mm, self.model, self.errors)
        self.end("Calibration complete — validation passed.", scores + f" Saved to {folder.resolve()}", True)

    def tick(self):
        try:
            if self.phase != "done":
                ok, frame = self.cap.read()
                if not ok or frame.shape[1::-1] != self.size:
                    self.end("The image stream was interrupted.", "Check the USB connection and resolution, then restart the tool.")
                    self.action.config(state="disabled")
                    return
                preview = cv.resize(frame, self.preview_size, interpolation=cv.INTER_AREA)
                if self.phase != "intro":
                    points, blur = detect(frame, self.board)
                    hint = pose_hint(points, blur, self.board, self.size, self.target)
                    w, h = self.preview_size
                    x, y = self.target.x, self.target.y
                    cv.rectangle(preview, (int((x - .075) * w), int((y - .075) * h)),
                                 (int((x + .075) * w), int((y + .075) * h)), (0, 220, 255), 2)
                    if points is not None:
                        shown = np.rint(points / self.size * self.preview_size).astype(np.int32)
                        grid = shown.reshape(self.board[1], self.board[0], 2)
                        outline = grid[[0, 0, -1, -1], [0, -1, -1, 0]]
                        cv.polylines(preview, [outline], True, (135, 245, 100), 2, cv.LINE_AA)
                        center = tuple(np.rint(shown.mean(axis=0)).astype(int))
                        cv.circle(preview, center, 6, (0, 220, 255), -1)
                    if hint:
                        self.anchor, self.still_frames = None, 0
                        self.status.config(text=hint)
                    else:
                        self.hold(points)
                self.display(preview)
        except (ValueError, OSError, cv.error) as exc:
            self.end("The procedure did not complete.", str(exc))
        self.root.after(35, self.tick)

    def hold(self, points):
        now = time.monotonic()
        # Chessboard orientation may flip 180 degrees between detections.
        if self.anchor is not None:
            drift = min(np.linalg.norm(p - self.anchor, axis=1).max() for p in (points, points[::-1]))
        if self.anchor is None or drift > .004 * self.size[0]:
            self.anchor, self.since, self.still_frames = points, now, 0
        self.still_frames += 1
        remaining = max(0., HOLD - (now - self.since))
        self.status.config(text=f"Position is good. Hold the board still for another {remaining:.1f} s.")
        if remaining == 0 and self.still_frames >= 3:
            self.accepted(points)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default=default_device(), help="V4L2 device (the TechNexion camera is selected automatically)")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--cyberrunner", dest="size", action="store_const", const=(1920, 1200),
                       help="capture at 1920 × 1200, like cam_publisher.py (default)")
    modes.add_argument("--720p", dest="size", action="store_const", const=(1280, 720),
                       help="calibrate the older 1280 × 720 mode")
    parser.set_defaults(size=(1920, 1200))
    parser.add_argument("--cols", type=int, default=8, help="number of inner corners horizontally")
    parser.add_argument("--rows", type=int, default=6, help="number of inner corners vertically")
    parser.add_argument("--square-mm", type=float, default=23., help="side length of one square in millimeters")
    parser.add_argument("--output", type=Path, default=Path("calibrations"), help="folder for the results")
    args = parser.parse_args()
    if min(args.cols, args.rows) < 3 or not (math.isfinite(args.square_mm) and args.square_mm > 0):
        parser.error("Each direction needs at least three inner corners, and the square size must be positive.")
    size = args.size
    cap = open_camera(args.device, size)
    try:
        root = tk.Tk()
        Guide(root, cap, args, size)
        root.mainloop()
    finally:
        cap.release()


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, cv.error, tk.TclError) as error:
        raise SystemExit(f"Calibration: {error}") from None
