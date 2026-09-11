# Copyright 2026 wlsgur0317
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

import dataclasses

from capstone_people.detector_backend import (
    Detection,
    make_backend,
    NullBackend,
)


def test_null_backend_returns_empty_and_unvalidated():
    backend = NullBackend()
    assert backend.name == 'null'
    assert backend.is_validated is False
    assert backend.detect(None) == []


def test_make_backend_onnx_falls_back_to_null_without_raising():
    backend = make_backend('onnx', None)
    assert backend.name == 'null'
    assert backend.is_validated is False


def test_make_backend_bogus_falls_back_to_null():
    backend = make_backend('bogus', None)
    assert backend.name == 'null'
    assert backend.is_validated is False


def test_detection_dataclass_field_types():
    det = Detection(
        x=1.0, y=2.0, w=3.0, h=4.0,
        score=0.9, class_id=0, class_label='person',
    )
    fields = {f.name: f.type for f in dataclasses.fields(det)}
    assert fields['x'] == 'float'
    assert fields['y'] == 'float'
    assert fields['w'] == 'float'
    assert fields['h'] == 'float'
    assert fields['score'] == 'float'
    assert fields['class_id'] == 'int'
    assert fields['class_label'] == 'str'

    assert isinstance(det.x, float)
    assert isinstance(det.class_id, int)
    assert isinstance(det.class_label, str)
