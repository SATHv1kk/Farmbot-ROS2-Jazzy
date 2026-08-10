#!/usr/bin/env python3
# Copyright 2026 Sathvik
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
Unit tests for generate_urdf.py's joint home-anchor computations.

Each axis joint's <origin> anchors "home" (the position at joint value
0) somewhere in the raw CAD export -- x_axis_joint and y_axis_joint had
no CAD reference part to anchor to at all (an earlier version used the
raw export position directly, which sat roughly in the *middle* of the
physical structure each rides on, not at a usable end), and
z_axis_joint's CAD reference part turned out to leave the toolhead's
lowest point only ~0.07 m above the bed *before* any downward travel.
All three silently drove a moving assembly off/through the physical
structure it's meant to stay within once commanded through its full
declared range. These pin each compute_*_axis_home_shift()'s anchoring
logic against the real geometry (rail/beam extents verified via mesh
vertex data, bed surface verified via the soil mesh) so a future
regression can't silently reintroduce any of these.
"""
import importlib.util
import os

SCRIPT_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    'scripts', 'generate_urdf.py')


def _load_generate_urdf():
    spec = importlib.util.spec_from_file_location(
        'generate_urdf', SCRIPT_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


generate_urdf = _load_generate_urdf()
compute_x_axis_home_shift = generate_urdf.compute_x_axis_home_shift
compute_y_axis_home_shift = generate_urdf.compute_y_axis_home_shift
compute_z_axis_home_shift = generate_urdf.compute_z_axis_home_shift
BED_SURFACE_Z = generate_urdf.BED_SURFACE_Z


def test_real_rail_and_wheel_data_matches_verified_shift():
    """
    The real export's rail/wheel data must reproduce the verified shift.

    Rail segments at raw Y = -1, 0, 1 (each 1.0 m, contiguous -> rail
    spans -1.5 to 1.5, 3.0 m total); gantry_wheel_plate at raw Y =
    -0.136. Travel is 2.7 m, leaving 0.3 m of slack split evenly (0.15 m
    margin at each end) -- confirmed against a live RViz jog through the
    full 0-2.7 m range after this fix (see test/CHECKLIST.md).
    """
    shift, rail_min, rail_max = compute_x_axis_home_shift(
        rail_segment_ys=[-1.0, 0.0, 1.0], gantry_wheel_y=-0.136)
    assert rail_min == -1.5
    assert rail_max == 1.5
    assert shift[0] == 0.0
    assert shift[2] == 0.0
    assert abs(shift[1] - (-1.214)) < 1e-6


def test_shift_centers_gantry_wheel_with_equal_margin_at_both_ends():
    """
    Wheel must sit an equal margin inside each rail end at x=0/x_travel.

    Not flush (0 clearance) and not off the rail.
    """
    rail_segment_ys = [-1.0, 0.0, 1.0]
    gantry_wheel_y = -0.136
    x_travel = 2.7
    shift, rail_min, rail_max = compute_x_axis_home_shift(
        rail_segment_ys, gantry_wheel_y, x_travel=x_travel)

    wheel_y_at_home = gantry_wheel_y + shift[1]
    wheel_y_at_full_travel = wheel_y_at_home + x_travel

    margin_near = wheel_y_at_home - rail_min
    margin_far = rail_max - wheel_y_at_full_travel
    assert margin_near > 0
    assert margin_far > 0
    assert abs(margin_near - margin_far) < 1e-9


def test_missing_rail_or_wheel_data_falls_back_to_verified_constants():
    """
    A future CAD export missing these specific parts must not crash.

    Falls back to the same verified rail span / wheel position as the
    real data above, rather than silently anchoring to (0, 0, 0) (which
    is exactly the bug this function fixes).
    """
    shift, rail_min, rail_max = compute_x_axis_home_shift(
        rail_segment_ys=[], gantry_wheel_y=None)
    assert rail_min == -1.5
    assert rail_max == 1.5
    assert abs(shift[1] - (-1.214)) < 1e-6


def test_travel_exceeding_rail_span_clamps_margin_to_zero_not_negative():
    """
    Margin must clamp to 0 if a future travel limit exceeds rail length.

    Flush anchoring, rather than a negative margin that starts the
    gantry off the rail before it even begins moving.
    """
    shift, rail_min, rail_max = compute_x_axis_home_shift(
        rail_segment_ys=[-1.0, 0.0, 1.0], gantry_wheel_y=-0.136,
        x_travel=10.0)
    wheel_y_at_home = -0.136 + shift[1]
    assert abs(wheel_y_at_home - rail_min) < 1e-9


def test_real_beam_and_wheel_data_matches_verified_y_shift():
    """
    The real export's beam/wheel data must reproduce the verified shift.

    X_AXIS parts (the gantry beam the cross-slide rides on) span raw-X
    -0.79025 to 0.7097 (~1.5 m, no separately-named rail part the way
    X_AXIS's own tracks have); v_wheel (a cross-slide contact wheel) at
    raw X -0.26046; cross_slide_plate (y_ref) at raw X -0.39125. Travel
    is 1.3 m, leaving ~0.2 m of slack split evenly (~0.1 m margin at
    each end) -- confirmed against a live RViz jog through the full
    0-1.3 m range after this fix (see test/CHECKLIST.md).
    """
    home_x, beam_min, beam_max = compute_y_axis_home_shift(
        beam_x_min=-0.79025, beam_x_max=0.7097,
        cross_slide_wheel_x=-0.26046, y_ref_x=-0.39125)
    assert beam_min == -0.79025
    assert beam_max == 0.7097
    assert abs(home_x - (-0.821065)) < 1e-6


def test_y_shift_centers_wheel_with_equal_margin_at_both_ends():
    """Wheel must sit an equal margin inside each beam end at y=0/y_travel."""
    beam_x_min, beam_x_max = -0.79025, 0.7097
    cross_slide_wheel_x = -0.26046
    y_ref_x = -0.39125
    y_travel = 1.3
    home_x, _, _ = compute_y_axis_home_shift(
        beam_x_min, beam_x_max, cross_slide_wheel_x, y_ref_x,
        y_travel=y_travel)

    # home_x replaces y_ref_x as the joint origin's X; the wheel's own
    # local offset from y_ref_x (baked into every Y_AXIS part already)
    # is unaffected, so the wheel's position at the new home is
    # home_x + (cross_slide_wheel_x - y_ref_x).
    wheel_x_at_home = home_x + (cross_slide_wheel_x - y_ref_x)
    wheel_x_at_full_travel = wheel_x_at_home + y_travel

    margin_near = wheel_x_at_home - beam_x_min
    margin_far = beam_x_max - wheel_x_at_full_travel
    assert margin_near > 0
    assert margin_far > 0
    assert abs(margin_near - margin_far) < 1e-9


def test_missing_beam_or_wheel_data_falls_back_to_verified_y_constants():
    """A future CAD export missing these specific parts must not crash."""
    home_x, beam_min, beam_max = compute_y_axis_home_shift(
        beam_x_min=None, beam_x_max=None,
        cross_slide_wheel_x=None, y_ref_x=-0.39125)
    assert beam_min == -0.79025
    assert beam_max == 0.7097
    assert abs(home_x - (-0.821065)) < 1e-6


def test_real_data_matches_verified_z_shift():
    """
    The real export's toolhead/motor-mount data must reproduce the shift.

    The lowest Z_AXIS part (the downward-facing camera, mounted low by
    design for an unobstructed view of the bed) sits at raw Z 0.046325;
    z_axis_motor_mount (z_ref) at raw Z 0.968825; bed surface at
    BED_SURFACE_Z. Confirmed against a live RViz jog through the full
    0 to -0.4 m range after this fix: camera lands exactly on the bed
    surface at full down travel (see test/CHECKLIST.md).
    """
    shift = compute_z_axis_home_shift(
        z_axis_min_raw_z=0.046325, z_ref_z=0.968825)
    assert abs(shift - 0.328675) < 1e-6


def test_z_shift_lands_lowest_point_exactly_on_bed_at_full_travel():
    """At z_axis_joint=-z_travel, the lowest point must sit on the bed."""
    z_axis_min_raw_z = 0.046325
    z_ref_z = 0.968825
    z_travel = 0.4
    shift = compute_z_axis_home_shift(
        z_axis_min_raw_z, z_ref_z, z_travel=z_travel)

    lowest_z_at_home = z_axis_min_raw_z + shift
    lowest_z_at_full_travel = lowest_z_at_home - z_travel
    assert abs(lowest_z_at_full_travel - BED_SURFACE_Z) < 1e-9
    # Home must sit *above* the bed, not below it or exactly on it --
    # otherwise there'd be no downward travel left to reach the bed.
    assert lowest_z_at_home > BED_SURFACE_Z


def test_missing_toolhead_data_falls_back_to_verified_z_constants():
    """A future CAD export missing these specific parts must not crash."""
    shift = compute_z_axis_home_shift(
        z_axis_min_raw_z=None, z_ref_z=None)
    assert abs(shift - 0.328675) < 1e-6
