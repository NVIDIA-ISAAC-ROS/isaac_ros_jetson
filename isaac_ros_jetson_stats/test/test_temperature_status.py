# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: MIT
#
# Permission is hereby granted, free of charge, to any person obtaining a
# copy of this software and associated documentation files (the "Software"),
# to deal in the Software without restriction, including without limitation
# the rights to use, copy, modify, merge, publish, distribute, sublicense,
# and/or sell copies of the Software, and to permit persons to whom the
# Software is furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
# FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
# DEALINGS IN THE SOFTWARE.

from diagnostic_msgs.msg import DiagnosticStatus
from isaac_ros_jetson_stats.utils import temp_status
import pytest


@pytest.mark.parametrize('temperature, expected', [
    (69, DiagnosticStatus.OK),
    (70, DiagnosticStatus.WARN),
    (80, DiagnosticStatus.ERROR),
])
def test_sensor_thresholds(temperature, expected):
    sensor = {'temp': temperature, 'max': 70, 'crit': 80, 'online': True}
    assert temp_status('jetson', 'CPU', sensor).level == expected


@pytest.mark.parametrize('temperature, expected', [
    (83, DiagnosticStatus.OK),
    (84, DiagnosticStatus.WARN),
    (100, DiagnosticStatus.ERROR),
])
def test_default_thresholds(temperature, expected):
    sensor = {'temp': temperature, 'online': True}
    assert temp_status('jetson', 'CPU', sensor).level == expected
