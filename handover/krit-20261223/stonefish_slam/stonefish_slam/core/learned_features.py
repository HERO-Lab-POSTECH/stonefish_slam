#!/usr/bin/env python3
"""Learned feature front end of the stereo loop method: SuperPoint keypoints and LightGlue matches.

The only module of the package that uses torch. torch and LightGlue are imported when a front end is built,
not when this file is — a run without the stereo method (or without torch) never loads them. Nothing is
downloaded: the two weight files must be on disk (``weights_dir``, laid out as torch.hub's cache:
``<dir>/checkpoints/<file>``; '' = torch's own cache, ``TORCH_HOME``), because the vehicle's computer and the
container have no network. The weights are NOT part of this repository or of the image (decision D5 of
tracks/stereo-loop-module-design.md is open: SuperPoint's inference file and weights are under a restrictive,
non-commercial licence).

LightGlue is cvg/LightGlue (Apache-2.0) at commit 5a650c444718caffc2669dc0094cde908f42dd73, its `lightglue`
Python package installed on the machine; this file does not vendor it. Its inference settings are upstream's
defaults (filter_threshold 0.1, depth_confidence 0.95, width_confidence 0.99), not parameters of this package.

``extract(gray)`` takes a grey uint8 image, resizes it online to ``resize`` px on its long side (upstream's
default 1024 — the 640 px simulator frames are enlarged by 1.6, which puts the keypoints on a 0.625 px grid,
tracks/camera-stereo-loop.md §11.6) and returns the keypoints in the original image's pixels.
"""

import hashlib
from pathlib import Path
from typing import NamedTuple

import numpy as np

SUPERPOINT_FILE = 'superpoint_v1.pth'                         # upstream SuperPoint.__init__'s url's file name
LIGHTGLUE_FILE = 'superpoint_lightglue_v0-1_arxiv.pth'       # f'{conf.weights}_{version}.pth', LightGlue v0.1_arxiv


class Feats(NamedTuple):
    """One image's features, on the host: kp (N, 2) float64 pixels, desc (N, 256) float32, size (2,) float32
    (width, height) of the image the keypoints are in."""
    kp: np.ndarray
    desc: np.ndarray
    size: np.ndarray


def weights_digest(paths) -> str:
    """Content hash of the weight files: which weights a null pool was drawn with."""
    h = hashlib.sha256()
    for p in paths:
        with open(p, 'rb') as fh:
            for block in iter(lambda: fh.read(1 << 20), b''):
                h.update(block)
    return h.hexdigest()[:16]


class LearnedFrontEnd:
    """SuperPoint + LightGlue on one device.

    Args:
        device: 'auto' (CUDA, else an error — the CPU path's cost has not been measured), 'cuda' or 'cpu'.
        max_keypoints: SuperPoint's keypoint budget (computation; LightGlue's README example).
        resize: SuperPoint's online resize of the long side, px (upstream default).
        weights_dir: see the module doc.
        torch_threads: torch's thread count, the one the stereo loop's cost was measured with (a computation
            setting, tracks/stereo-loop-module-design.md §5). ``torch.set_num_threads`` is process-wide: it holds
            for every torch user of the process, not for this front end alone. Nothing else of the process is
            touched — not OpenCV's thread count, not OMP_NUM_THREADS (an environment variable read when numpy's
            BLAS is loaded, long before this runs; set it where the process starts).

    Raises:
        ImportError (torch or lightglue missing), RuntimeError (no CUDA for 'auto'), FileNotFoundError (a weight
        file missing) — the caller decides what a missing front end means (CameraLoopInput.create: error, no
        camera loop source).
    """

    def __init__(self, device: str = 'auto', max_keypoints: int = 2048, resize: int = 1024, weights_dir: str = '',
                 torch_threads: int = 2):
        import torch
        from lightglue import LightGlue, SuperPoint
        torch.set_num_threads(int(torch_threads))
        if device == 'auto':
            if not torch.cuda.is_available():
                raise RuntimeError("device 'auto' and no CUDA device (the CPU path is not measured; "
                                   "loop.camera.device: cpu runs it anyway)")
            device = 'cuda'
        if weights_dir:
            torch.hub.set_dir(weights_dir)
        ckpt = Path(torch.hub.get_dir()) / 'checkpoints'
        files = [ckpt / SUPERPOINT_FILE, ckpt / LIGHTGLUE_FILE]
        missing = [str(f) for f in files if not f.is_file()]
        if missing:
            raise FileNotFoundError(f"weights not on disk (no download): {', '.join(missing)}")
        self.torch = torch
        self.device = torch.device(device)
        self.max_keypoints, self.resize = int(max_keypoints), int(resize)
        self.weights = weights_digest(files)
        self.sp = SuperPoint(max_num_keypoints=self.max_keypoints).eval().to(self.device)
        self.lg = LightGlue(features='superpoint').eval().to(self.device)

    def extract(self, gray: np.ndarray) -> Feats:
        """Features of a grey uint8 image (H, W)."""
        t = self.torch.from_numpy(np.ascontiguousarray(gray)).float().div(255.0)[None, None].to(self.device)
        with self.torch.inference_mode():
            f = self.sp.extract(t, resize=self.resize)
        return Feats(f['keypoints'][0].cpu().numpy().astype(np.float64), f['descriptors'][0].cpu().numpy(),
                     f['image_size'][0].cpu().numpy().astype(np.float32))

    def match(self, fa: Feats, fb: Feats):
        """(matches (K, 2) int32 — index into fa, index into fb —, scores (K,) float32)."""
        def batch(f):
            return dict(keypoints=self.torch.from_numpy(f.kp.astype(np.float32))[None].to(self.device),
                        descriptors=self.torch.from_numpy(f.desc)[None].to(self.device),
                        image_size=self.torch.from_numpy(f.size)[None].to(self.device))
        with self.torch.inference_mode():
            out = self.lg({'image0': batch(fa), 'image1': batch(fb)})
        return out['matches'][0].cpu().numpy().astype(np.int32), out['scores'][0].cpu().numpy().astype(np.float32)

    def conditions(self) -> dict:
        """What the features (and so a null pool drawn with them) depend on."""
        return dict(detector='superpoint', matcher='lightglue', max_keypoints=self.max_keypoints,
                    resize=self.resize, weights=self.weights)
