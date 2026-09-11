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

"""Unit tests for the bbox + aligned depth -> 3D person position estimator."""

import math

from capstone_people.person_range import (
    estimate_person_position,
    PinholeIntrinsics,
    RangeConfig,
    RangeStatus,
)


def make_intrinsics(width=160, height=120, fx=138.56):
    """Intrinsics matching the synthetic 160x120 / 60 deg HFOV camera."""
    return PinholeIntrinsics(
        fx=fx, fy=fx, cx=(width - 1) / 2.0, cy=(height - 1) / 2.0,
        width=width, height=height,
    )


def constant_depth(width, height, value):
    """Build a depth image in metres, filled with one value."""
    return [[value] * width for _ in range(height)]


def test_centred_person_lands_on_the_optical_axis():
    intr = make_intrinsics()
    depth = constant_depth(intr.width, intr.height, 2.5)
    pos = estimate_person_position(
        depth, intr, intr.cx, intr.cy, 40.0, 90.0)

    assert pos.valid
    assert pos.status == RangeStatus.OK
    assert math.isclose(pos.z, 2.5, abs_tol=1e-9)
    assert math.isclose(pos.x, 0.0, abs_tol=1e-9)
    assert math.isclose(pos.y, 0.0, abs_tol=1e-9)
    # Euclidean range and optical-axis depth coincide only on the axis.
    assert math.isclose(pos.range_m, 2.5, abs_tol=1e-9)


def test_off_axis_person_is_projected_with_the_intrinsics():
    intr = make_intrinsics()
    depth = constant_depth(intr.width, intr.height, 3.0)
    # 30 px right of the principal point.
    u = intr.cx + 30.0
    pos = estimate_person_position(depth, intr, u, intr.cy, 40.0, 90.0)

    assert pos.valid
    assert math.isclose(pos.z, 3.0, abs_tol=1e-9)
    assert math.isclose(pos.x, 30.0 * 3.0 / intr.fx, rel_tol=1e-12)
    # Off axis, the euclidean range is strictly larger than the axial depth.
    assert pos.range_m > pos.z


def test_zero_and_non_finite_depth_are_not_measurements():
    intr = make_intrinsics()
    depth = constant_depth(intr.width, intr.height, 0.0)
    pos = estimate_person_position(depth, intr, intr.cx, intr.cy, 40.0, 90.0)
    assert not pos.valid
    assert pos.status == RangeStatus.TOO_FEW_VALID_PIXELS
    assert math.isnan(pos.z), 'an unmeasured person must not get a number'

    nan_depth = constant_depth(intr.width, intr.height, float('nan'))
    assert not estimate_person_position(
        nan_depth, intr, intr.cx, intr.cy, 40.0, 90.0).valid
    inf_depth = constant_depth(intr.width, intr.height, float('inf'))
    assert not estimate_person_position(
        inf_depth, intr, intr.cx, intr.cy, 40.0, 90.0).valid


def test_sparse_dropouts_still_yield_a_position():
    intr = make_intrinsics()
    depth = constant_depth(intr.width, intr.height, 2.0)
    # Knock out every other row inside the sampled patch.
    for v in range(0, intr.height, 2):
        for u in range(intr.width):
            depth[v][u] = 0.0

    pos = estimate_person_position(depth, intr, intr.cx, intr.cy, 60.0, 100.0)
    assert pos.valid
    assert math.isclose(pos.z, 2.0, abs_tol=1e-9)
    assert pos.n_valid < pos.n_sampled


def test_background_mixing_is_rejected_not_averaged():
    """A patch straddling the person and a far wall must refuse to answer."""
    intr = make_intrinsics()
    depth = constant_depth(intr.width, intr.height, 5.0)   # far wall
    # Left half of the sampled patch is the person at 1.5 m.
    for v in range(intr.height):
        for u in range(0, int(intr.cx)):
            depth[v][u] = 1.5

    pos = estimate_person_position(depth, intr, intr.cx, intr.cy, 60.0, 100.0)
    assert not pos.valid
    assert pos.status == RangeStatus.AMBIGUOUS_DEPTH
    # The naive answer would have been the mean, ~3.25 m, which is a spot where
    # nothing exists at all.
    assert math.isnan(pos.z)


def test_median_ignores_a_few_stray_pixels():
    intr = make_intrinsics()
    depth = constant_depth(intr.width, intr.height, 2.0)
    # A handful of glinting pixels reading much closer.
    for v in range(int(intr.cy) - 2, int(intr.cy) + 2):
        depth[v][int(intr.cx)] = 0.35

    pos = estimate_person_position(depth, intr, intr.cx, intr.cy, 60.0, 100.0)
    assert pos.valid
    assert math.isclose(pos.z, 2.0, abs_tol=0.05), 'the median must resist outliers'


def test_missing_inputs_are_reported_not_guessed():
    intr = make_intrinsics()
    depth = constant_depth(intr.width, intr.height, 2.0)

    assert estimate_person_position(
        None, intr, 10, 10, 20, 20).status == RangeStatus.NO_DEPTH_IMAGE
    assert estimate_person_position(
        [], intr, 10, 10, 20, 20).status == RangeStatus.NO_DEPTH_IMAGE
    assert estimate_person_position(
        depth, None, 10, 10, 20, 20).status == RangeStatus.NO_INTRINSICS

    bad_intr = PinholeIntrinsics(fx=0.0, fy=0.0, cx=0.0, cy=0.0, width=0, height=0)
    assert not bad_intr.valid()
    assert estimate_person_position(
        depth, bad_intr, 10, 10, 20, 20).status == RangeStatus.NO_INTRINSICS


def test_box_entirely_outside_the_image_is_rejected():
    intr = make_intrinsics()
    depth = constant_depth(intr.width, intr.height, 2.0)
    pos = estimate_person_position(depth, intr, -500.0, -500.0, 20.0, 20.0)
    assert not pos.valid
    assert pos.status == RangeStatus.BOX_OUTSIDE_IMAGE


def test_range_gate_excludes_out_of_range_depth():
    intr = make_intrinsics()
    cfg = RangeConfig(min_depth_m=0.5, max_depth_m=3.0)

    too_far = constant_depth(intr.width, intr.height, 7.0)
    assert estimate_person_position(
        too_far, intr, intr.cx, intr.cy, 60.0, 100.0,
        cfg).status == RangeStatus.TOO_FEW_VALID_PIXELS

    too_near = constant_depth(intr.width, intr.height, 0.1)
    assert estimate_person_position(
        too_near, intr, intr.cx, intr.cy, 60.0, 100.0,
        cfg).status == RangeStatus.TOO_FEW_VALID_PIXELS


def test_millimetre_and_metre_inputs_agree_after_one_conversion():
    """Guards the same double-scaling bug the depth pipeline guards against."""
    intr = make_intrinsics()
    metres = constant_depth(intr.width, intr.height, 1.234)
    millimetres_raw = [[1234] * intr.width for _ in range(intr.height)]
    converted = [[v * 1e-3 for v in row] for row in millimetres_raw]

    a = estimate_person_position(metres, intr, intr.cx, intr.cy, 40.0, 90.0)
    b = estimate_person_position(converted, intr, intr.cx, intr.cy, 40.0, 90.0)
    assert a.valid and b.valid
    assert math.isclose(a.z, b.z, abs_tol=1e-9)
    assert math.isclose(a.z, 1.234, abs_tol=1e-9)
