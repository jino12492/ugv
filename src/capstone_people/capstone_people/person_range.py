# Copyright 2026 rescue-ugv-project
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Turn a 2D person bounding box plus an aligned depth image into a 3D position.

This module is pure Python with no ROS imports so the geometry can be unit
tested directly.

WHY THIS EXISTS AND WHAT CHANGED: an earlier design had a plain RGB person
camera, which meant range could only have come from fusing a 2D LiDAR scan
with the image -- a fusion this project never validated. With an RGB-D person
camera the depth is measured in the same optical frame as the detection, so a
position can be computed directly. That removes the fusion problem; it does
NOT remove the need to validate the result on real hardware.

Known failure modes this code tries to be honest about:

* A bounding box always contains background around the person. Taking the mean
  depth over the whole box mixes the person with the wall behind them. The
  estimator therefore samples an inner patch and uses a MEDIAN, and reports the
  spread so a caller can reject a mixed sample.
* Depth dropouts on clothing, hair and dark fabric are common. If too few
  pixels in the patch are valid, no position is produced -- an unmeasured
  person is not a person at range zero.
* The value produced is the distance to the person's VISIBLE SURFACE along the
  optical axis, not to their centre of mass.
* Depth aligned to the colour stream and raw depth have different intrinsics.
  Passing the wrong CameraInfo silently scales the result.
"""

from dataclasses import dataclass
import math
from typing import Optional, Sequence


class RangeStatus:
    """Why a position was or was not produced."""

    OK = 'OK'
    NO_DEPTH_IMAGE = 'NO_DEPTH_IMAGE'
    NO_INTRINSICS = 'NO_INTRINSICS'
    BOX_OUTSIDE_IMAGE = 'BOX_OUTSIDE_IMAGE'
    TOO_FEW_VALID_PIXELS = 'TOO_FEW_VALID_PIXELS'
    AMBIGUOUS_DEPTH = 'AMBIGUOUS_DEPTH'


@dataclass(frozen=True)
class PinholeIntrinsics:
    """Intrinsics of the image the depth values belong to."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    def valid(self) -> bool:
        """Report whether the intrinsics could plausibly come from a camera."""
        return (
            all(math.isfinite(v) for v in (self.fx, self.fy, self.cx, self.cy))
            and self.fx > 1.0
            and self.fy > 1.0
            and self.width > 0
            and self.height > 0
        )


@dataclass(frozen=True)
class RangeConfig:
    """Tuning for the estimator. None of these are measured values."""

    # Fraction of the bounding box, centred, that is sampled. A person rarely
    # fills the corners of their own box.
    patch_fraction: float = 0.4
    # Below this many valid depth samples, refuse to answer.
    min_valid_pixels: int = 20
    # Below this fraction of the sampled patch being valid, refuse to answer.
    min_valid_ratio: float = 0.15
    # If the middle 80% of the samples span more than this, the patch is
    # probably straddling the person and the background.
    max_depth_spread_m: float = 0.60
    min_depth_m: float = 0.20
    max_depth_m: float = 8.0


@dataclass(frozen=True)
class PersonPosition:
    """A 3D position in the depth camera's OPTICAL frame (x right, y down, z fwd)."""

    x: float
    y: float
    z: float
    status: str
    n_valid: int
    n_sampled: int
    depth_spread_m: float

    @property
    def valid(self) -> bool:
        """Report whether a position was actually measured."""
        return self.status == RangeStatus.OK

    @property
    def range_m(self) -> float:
        """Return the euclidean distance from the lens, NOT the axial depth."""
        return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)


def _percentile(sorted_values: Sequence[float], q: float) -> float:
    """Linear-interpolated percentile of an already sorted sequence."""
    if not sorted_values:
        return float('nan')
    if len(sorted_values) == 1:
        return sorted_values[0]
    pos = q * (len(sorted_values) - 1)
    lo = int(math.floor(pos))
    hi = min(lo + 1, len(sorted_values) - 1)
    frac = pos - lo
    return sorted_values[lo] * (1.0 - frac) + sorted_values[hi] * frac


def _invalid(status: str, n_valid: int = 0, n_sampled: int = 0,
             spread: float = float('nan')) -> PersonPosition:
    return PersonPosition(
        x=float('nan'), y=float('nan'), z=float('nan'),
        status=status, n_valid=n_valid, n_sampled=n_sampled,
        depth_spread_m=spread,
    )


def estimate_person_position(
    depth_m,
    intrinsics: Optional[PinholeIntrinsics],
    bbox_center_x: float,
    bbox_center_y: float,
    bbox_width: float,
    bbox_height: float,
    config: RangeConfig = RangeConfig(),
) -> PersonPosition:
    """
    Estimate a person's 3D position from a bbox and an aligned depth image.

    ``depth_m`` is indexable as ``depth_m[v][u]`` and holds METRES, with 0 or a
    non-finite value meaning "no measurement" (REP 118). Callers holding raw
    uint16 millimetres must convert exactly once before calling.

    Returns a PersonPosition whose ``valid`` is False, with a ``status``
    explaining why, whenever a trustworthy position cannot be produced. It
    never guesses.
    """
    if depth_m is None or len(depth_m) == 0:
        return _invalid(RangeStatus.NO_DEPTH_IMAGE)
    if intrinsics is None or not intrinsics.valid():
        return _invalid(RangeStatus.NO_INTRINSICS)

    height = len(depth_m)
    width = len(depth_m[0])

    frac = min(max(config.patch_fraction, 0.05), 1.0)
    half_w = max(1.0, bbox_width * frac / 2.0)
    half_h = max(1.0, bbox_height * frac / 2.0)

    u0 = int(math.floor(bbox_center_x - half_w))
    u1 = int(math.ceil(bbox_center_x + half_w))
    v0 = int(math.floor(bbox_center_y - half_h))
    v1 = int(math.ceil(bbox_center_y + half_h))

    u0c, u1c = max(0, u0), min(width, u1)
    v0c, v1c = max(0, v0), min(height, v1)
    if u0c >= u1c or v0c >= v1c:
        return _invalid(RangeStatus.BOX_OUTSIDE_IMAGE)

    samples = []
    n_sampled = 0
    for v in range(v0c, v1c):
        row = depth_m[v]
        for u in range(u0c, u1c):
            n_sampled += 1
            d = float(row[u])
            if not math.isfinite(d) or d == 0.0:
                continue
            if d < config.min_depth_m or d > config.max_depth_m:
                continue
            samples.append(d)

    n_valid = len(samples)
    if n_valid < config.min_valid_pixels or (
        n_sampled > 0 and n_valid / n_sampled < config.min_valid_ratio
    ):
        # A person we could not measure is not a person at range zero.
        return _invalid(RangeStatus.TOO_FEW_VALID_PIXELS, n_valid, n_sampled)

    samples.sort()
    # Trimmed spread: ignore the extreme 10% on each side so a couple of stray
    # pixels do not veto an otherwise clean sample.
    spread = _percentile(samples, 0.9) - _percentile(samples, 0.1)
    if spread > config.max_depth_spread_m:
        # The patch is straddling the person and whatever is behind them.
        return _invalid(RangeStatus.AMBIGUOUS_DEPTH, n_valid, n_sampled, spread)

    z = _percentile(samples, 0.5)
    x = (bbox_center_x - intrinsics.cx) * z / intrinsics.fx
    y = (bbox_center_y - intrinsics.cy) * z / intrinsics.fy
    return PersonPosition(
        x=x, y=y, z=z, status=RangeStatus.OK,
        n_valid=n_valid, n_sampled=n_sampled, depth_spread_m=spread,
    )
