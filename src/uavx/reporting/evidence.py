"""Image evidence: the frame a detection was made from, stored with a hash so its integrity can be checked on arrival."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np

from uavx.reporting_contract import EvidenceReference


def verify_blob(blob: Optional[bytes], expected_sha256: str) -> bool:
    return blob is not None and hashlib.sha256(blob).hexdigest() == expected_sha256


class EvidenceStore:
    """Keeps one JPEG per detection, with a JSON sidecar saying what produced it."""

    def __init__(self, directory: str | Path, jpeg_quality: int = 90):
        self.directory = Path(directory)
        self.jpeg_quality = int(jpeg_quality)

    def save(self, detection_id: str, observation_id: str, image_bgr: np.ndarray,
             context: Dict[str, Any]) -> Tuple[EvidenceReference, bytes]:
        ok, encoded = cv2.imencode(".jpg", image_bgr, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if not ok:
            raise ValueError(f"could not encode evidence for {detection_id}")
        blob = encoded.tobytes()
        digest = hashlib.sha256(blob).hexdigest()
        self.directory.mkdir(parents=True, exist_ok=True)
        path = self.directory / f"{detection_id}.jpg"
        path.write_bytes(blob)
        (self.directory / f"{detection_id}.json").write_text(
            json.dumps({"detection_id": detection_id, "observation_id": observation_id, "sha256": digest, **context},
                       indent=2, default=str) + "\n")
        reference = EvidenceReference(evidence_id=f"EV_{detection_id}", detection_id=detection_id,
                                      observation_id=observation_id, sha256=digest, uri=str(path), size_bytes=len(blob))
        return reference, blob
