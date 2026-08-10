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
Unit tests for generate_urdf.py's CAD part -> axis classifier.

These exercise categorize_part() directly against real part names taken
from the Onshape export, rather than relying on a full colcon build to
implicitly validate the classification (the previous test coverage was
lint/URDF-validity only -- it would not catch a part silently landing
in the wrong kinematic link).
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
categorize_part = generate_urdf.categorize_part
extract_part_name = generate_urdf.extract_part_name
load_onshape_categories = generate_urdf.load_onshape_categories


# categorize_part() is now a minimal fallback for a part missing from
# onshape_part_categories.json (see that file's docstring in
# generate_urdf.py) -- these test its own small, honest logic, not
# real-world part placement. Real placement is covered by
# test_onshape_categories_take_priority_over_keyword_fallback below,
# which reads the actual authoritative file.

def test_unnumbered_motor_encoder_pulley_resolve_to_y_axis():
    """
    Bare motor/encoder/pulley names are the Y-axis instance.

    Not X1 as the generic name might suggest -- verified against the
    exact raw CAD position, which matches cross_slide_plate. The one
    piece of real domain knowledge categorize_part() keeps rather than
    deferring to the static-base default (see its docstring).
    """
    assert categorize_part('nema_17_stepper_motor') == 'Y_AXIS'
    assert categorize_part('rotary_encoder') == 'Y_AXIS'
    assert categorize_part('gt2_pulley___20_tooth') == 'Y_AXIS'


def test_numbered_2_motor_encoder_resolves_to_z_axis():
    """
    The '_2' motor/encoder instance is the Z-axis motor.

    Not a second X motor -- its raw position is an exact match for
    z_axis_motor_mount. Pulley has no '_2'-to-Z case: Z rides a
    leadscrew, not a belt, so there is no Z-axis pulley at all.
    """
    assert categorize_part('nema_17_stepper_motor_2') == 'Z_AXIS'
    assert categorize_part('rotary_encoder_2') == 'Z_AXIS'


def test_remaining_numbered_variants_default_to_static_base():
    """
    Everything categorize_part() doesn't specifically know defaults BASE.

    '_3'/'_4' motor/encoder and pulley's '_2'/'_3' are actually the two
    X-axis instances (one per gantry column, see docs/DESIGN.md) --
    categorize_part() deliberately does *not* special-case them: it only
    ever runs when onshape_part_categories.json (which does cover them)
    is missing a part, and a static-base default that's visibly wrong
    when jogged is a more honest failure mode than a guess dressed up to
    look complete. See categorize_part's docstring.
    """
    assert categorize_part('nema_17_stepper_motor_3') == 'BASE'
    assert categorize_part('nema_17_stepper_motor_4') == 'BASE'
    assert categorize_part('rotary_encoder_3') == 'BASE'
    assert categorize_part('rotary_encoder_4') == 'BASE'
    assert categorize_part('gt2_pulley___20_tooth_2') == 'BASE'
    assert categorize_part('gt2_pulley___20_tooth_3') == 'BASE'


def test_unknown_part_falls_back_to_static_base():
    """An unrecognised part name (e.g. from a future CAD revision) is BASE."""
    assert categorize_part('some_brand_new_unrecognised_part') == 'BASE'


def test_extract_part_name_strips_prefix():
    """The long infrastructure prefix must be stripped from link names."""
    prefixed = (
        'supporting_infrastructure__infrastructure_default_farmbot_default_'
        'farmduino'
    )
    assert extract_part_name(prefixed) == 'farmduino'


def test_extract_part_name_bare_prefix_is_infrastructure_base():
    """The prefix alone (no suffix) names the infrastructure base link."""
    bare_prefix = (
        'supporting_infrastructure__infrastructure_default_farmbot_default'
    )
    assert extract_part_name(bare_prefix) == '__infrastructure_base__'


def test_extract_part_name_passthrough_for_unprefixed_names():
    """A link name without the infrastructure prefix passes through as-is."""
    assert extract_part_name('gantry_main_beam') == 'gantry_main_beam'


def test_onshape_categories_take_priority_over_keyword_fallback():
    """
    The real Onshape subassembly data is authoritative when present.

    These parts were misclassified by the old name/position heuristics
    (see docs/DESIGN.md) and are only correct now because
    onshape_part_categories.json is consulted before categorize_part().
    """
    categories = load_onshape_categories()
    assert categories, (
        'onshape_part_categories.json missing or empty -- regenerate it '
        'per docs/DESIGN.md before running this test'
    )
    assert categories['leadscrew_block'] == 'Y_AXIS'
    assert categories['electronics_box'] == 'X_AXIS'
    assert categories['seeder'] == 'BASE'
    assert categories['3_slot_toolbay__slots_default'] == 'BASE'
    assert categories['main_carton__lid_closed'] == 'EXCLUDE'


def test_x_axis_belt_stays_fixed_to_the_static_base():
    """
    x_axis_belt is intentionally left on BASE, not overridden to X_AXIS.

    A rigid single mesh captures one static loop shape; carrying the
    *entire* mesh along with the gantry (tried and reverted -- see
    test/CHECKLIST.md) makes the far, CAD-snapshot end poke out past
    the frame at other X positions, visibly worse than leaving it fixed
    to the base, which is also what the real subassembly data says.
    """
    categories = load_onshape_categories()
    assert categories['x_axis_belt__axis_default_farmbot_default'] == 'BASE'
    assert categories[
        'x_axis_belt__axis_default_farmbot_default_2'] == 'BASE'


def test_y_and_z_destined_cables_stay_on_their_real_subassembly():
    """
    Motor/encoder/UTM/vacuum-pump cables are no longer name-overridden.

    cable_axis_override() (and the belt override before it) forced these
    off their real CAD subassembly and onto whichever axis they
    functionally terminate at. Reverted for the same reason as the belt:
    fixing X_AXIS/Y_AXIS/Z_AXIS's home positions to stay within physical
    bounds (compute_x_axis_home_shift() and friends) necessarily moves
    each axis's frame away from the raw CAD snapshot every one of these
    cable meshes was drawn assuming -- rigidly forcing the mesh onto the
    shifted frame then visibly stretches/pokes it out past the frame,
    since the mesh shape doesn't know about the shift. The real
    subassembly value (mostly X_AXIS -- these meshes are grouped with
    the gantry's own harness in the real Onshape document) is trusted
    as-is for every cable now, same as the belt.
    """
    categories = load_onshape_categories()
    assert categories['motor_cable___y__configuration_default'] == 'X_AXIS'
    assert categories['encoder_cable___y__configuration_default'] == 'X_AXIS'
    assert categories['utm_cable___y__farmbot_default'] == 'X_AXIS'
    assert (categories['vacuum_pump_cable___y__farmbot_default']
            == 'X_AXIS')
    assert categories['motor_cable___zy__configuration_default'] == 'X_AXIS'
    assert (categories['encoder_cable___zy__configuration_default']
            == 'X_AXIS')
