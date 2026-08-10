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
Generate a kinematic URDF from the detailed FarmBot Genesis URDF.

Reads the existing detailed URDF, categorizes all parts by axis,
and produces a simplified URDF with 3 prismatic joints forming
the kinematic tree: base → x_axis → y_axis → z_axis.
"""

from copy import deepcopy
import json
import os
import shutil
import sys
import xml.etree.ElementTree as ET

URDF_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DETAILED_URDF = os.path.join(URDF_DIR, 'farmbot_genesis_detailed.urdf')
ORIGINAL_URDF = os.path.join(URDF_DIR, 'farmbot_genesis.urdf')
OUTPUT_URDF = os.path.join(URDF_DIR, 'farmbot_genesis.urdf')
ONSHAPE_CATEGORIES_PATH = os.path.join(
    SCRIPT_DIR, 'onshape_part_categories.json')

PREFIX = 'supporting_infrastructure__infrastructure_default_farmbot_default'
PREFIX_UNDERSCORE = PREFIX + '_'

# ---------------------------------------------------------------------------
# Categorization
# ---------------------------------------------------------------------------
#
# The authoritative source is onshape_part_categories.json: for each part,
# which axis it is actually attached to, read directly from the real
# Onshape assembly's own subassembly structure (Gantry / Cross-Slide /
# Z-Axis / Tracks / Supporting Infrastructure / Loaded Toolbays / Loaded
# X-Axis Cable Carrier), not guessed from its name or CAD position. See
# docs/DESIGN.md for how it was generated and what it corrected.
#
# An earlier keyword-matching version of categorize_part() lived here and
# is deliberately not kept even as a fallback: it shipped real parts on
# the wrong axis in ways this file's own git history documents in detail
# (electronics_box/farmduino on the gantry not the base, leadscrew_block
# on the cross-slide not Z, seeder/seed_bin/watering_nozzle/soil_sensor
# idle in the static toolbay dock not mounted on Z, and more). A keyword
# list that looks authoritative while being wrong for dozens of specific,
# named real parts is worse than a small, honestly-labelled fallback --
# see categorize_part below.


def extract_part_name(link_name: str) -> str:
    """Return the part name with the URDF prefix stripped."""
    if link_name.startswith(PREFIX_UNDERSCORE):
        return link_name[len(PREFIX_UNDERSCORE):]
    if link_name == PREFIX:
        return '__infrastructure_base__'
    return link_name


def load_onshape_categories() -> dict:
    """
    Load the authoritative part-name -> axis mapping.

    Derived from the real Onshape assembly's own subassembly structure
    rather than guessed from names or positions. Values are one of
    'BASE'/'X_AXIS'/'Y_AXIS'/'Z_AXIS'/'EXCLUDE' ('EXCLUDE' for parts that
    are not part of the assembled machine at all, e.g. shipping
    packaging or spare tools -- see docs/DESIGN.md).
    """
    if not os.path.exists(ONSHAPE_CATEGORIES_PATH):
        return {}
    with open(ONSHAPE_CATEGORIES_PATH) as f:
        return json.load(f)


def categorize_part(part_name: str) -> str:
    """
    Minimal fallback for a part missing from onshape_part_categories.json.

    Real classification comes from that file (see load_onshape_categories),
    built from the real Onshape assembly's own subassembly structure. This
    only runs for a part that file doesn't cover -- e.g. a future CAD
    revision adds a part before scripts/build_onshape_categories.py is
    re-run -- and main() prints a warning whenever it's used, since it is
    a guess, not a lookup. An unrecognised part is placed on the static
    base: a part that should have moved with an axis will visibly stay
    behind when that axis is jogged, which is a far more obvious signal
    to go regenerate the category file than a guess that happens to look
    plausible.

    The one piece of real, verified-by-position domain knowledge worth
    keeping as a guess rather than deferring entirely to the static-base
    default: the unnumbered and '_2' motor/encoder instances are
    Onshape's Y-axis and Z-axis motors respectively, not X1/X2 as their
    generic name suggests (see docs/DESIGN.md) -- though
    onshape_part_categories.json already covers exactly this case, so it
    only matters if that file is missing entirely.
    """
    name = part_name.lower()
    if name in ('nema_17_stepper_motor', 'rotary_encoder',
                'gt2_pulley___20_tooth'):
        return 'Y_AXIS'
    if name in ('nema_17_stepper_motor_2', 'rotary_encoder_2'):
        return 'Z_AXIS'

    return 'BASE'


# ---------------------------------------------------------------------------
# Math helpers
# ---------------------------------------------------------------------------

def parse_origin(elem) -> tuple:
    """Return (xyz_tuple, rpy_tuple) parsed from an <origin> element."""
    xyz_str = elem.get('xyz', '0 0 0')
    rpy_str = elem.get('rpy', '0 0 0')
    xyz = tuple(float(v) for v in xyz_str.split())
    rpy = tuple(float(v) for v in rpy_str.split())
    return xyz, rpy


def sub_xyz(a, b):
    """Return component-wise subtraction a - b."""
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def add_xyz(a, b):
    """Return component-wise addition a + b."""
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def is_near_zero_rpy(rpy):
    """Return True if all roll/pitch/yaw values are near zero."""
    return all(abs(v) < 1e-6 for v in rpy)


def fmt_xyz(xyz):
    """Return space-separated string from an (x, y, z) tuple."""
    return f'{xyz[0]:.8g} {xyz[1]:.8g} {xyz[2]:.8g}'


def fmt_rpy(rpy):
    """Return space-separated string from a (roll, pitch, yaw) tuple."""
    return f'{rpy[0]:.8g} {rpy[1]:.8g} {rpy[2]:.8g}'


# ---------------------------------------------------------------------------
# XML helpers
# ---------------------------------------------------------------------------

def indent_xml(elem, level=0, spaces='  '):
    """Pretty-print XML element tree (in-place)."""
    indent = '\n' + spaces * level
    if len(elem):
        if not elem.text or not elem.text.strip():
            elem.text = indent + spaces
        for sub in elem:
            indent_xml(sub, level + 1, spaces)
        if not elem.tail or not elem.tail.strip():
            elem.tail = indent
    else:
        if level and (not elem.tail or not elem.tail.strip()):
            elem.tail = indent


def new_element(tag, attrib=None, text=None, **extra):
    """Create an XML element with optional attributes and text."""
    el = ET.Element(tag, attrib=(attrib or {}))
    if text is not None:
        el.text = text
    for k, v in extra.items():
        el.set(k, str(v))
    return el


def new_origin(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    """Create an <origin> element with given translation and rotation."""
    return new_element('origin', xyz=fmt_xyz(xyz), rpy=fmt_rpy(rpy))


def new_limit(effort, velocity, lower=None, upper=None):
    """Create a <limit> element for a joint."""
    attrs = {'effort': str(effort), 'velocity': str(velocity)}
    if lower is not None:
        attrs['lower'] = str(lower)
    if upper is not None:
        attrs['upper'] = str(upper)
    return new_element('limit', **attrs)


def _center_contact_in_bounds(bound_min, bound_max, contact_pos, travel):
    """
    Return the shift to add to contact_pos so its travel centers in bounds.

    Shared centering math for compute_x_axis_home_shift() and
    compute_y_axis_home_shift(): a moving contact point (a wheel) needs
    equal slack at both ends of a static structure (a rail/beam) it
    can't be driven past. If travel meets or exceeds the available span,
    margin clamps to 0 (flush anchoring) rather than going negative.
    """
    margin = max(((bound_max - bound_min) - travel) / 2.0, 0.0)
    return (bound_min + margin) - contact_pos


def compute_x_axis_home_shift(
        rail_segment_ys, gantry_wheel_y,
        x_travel=2.7, rail_half_length=0.5):
    """
    Compute x_axis_joint's home-anchor offset (see main()'s call site).

    Unlike Y_AXIS/Z_AXIS (anchored to cross_slide_plate /
    z_axis_motor_mount), X_AXIS parts were never re-anchored at all --
    they used the raw CAD export position directly as "home", on the
    assumption that position already sits at one physical end of the
    rail. It doesn't: the rails (track_extrusion, 3 x 1.0 m segments,
    confirmed contiguous from their own mesh extents) run exactly 3.0 m,
    and the raw export's gantry position sits roughly in the *middle*
    of that span -- so driving the full 2.7 m of travel from there runs
    the gantry straight off the end of the rail. Anchor instead to
    gantry_wheel_plate (the part that actually rides the rail), placed
    with equal margin at both rail ends.

    rail_segment_ys is the raw joint-origin Y of each track_extrusion
    instance (its segment center); gantry_wheel_y is the raw
    joint-origin Y of gantry_wheel_plate. Both fall back to a verified
    constant if empty/None (the part is missing from this export).
    x_travel is x_axis_joint's declared travel range, in meters.
    rail_half_length is each track_extrusion segment's own half-length
    (segment is exactly 1.0 m in its own mesh, confirmed via its STL
    vertex extent).

    Returns a (0, y, 0) tuple to use as x_axis_joint's <origin> xyz,
    plus the rail_min/rail_max bounds it computed (for logging).
    """
    if rail_segment_ys:
        rail_min = min(rail_segment_ys) - rail_half_length
        rail_max = max(rail_segment_ys) + rail_half_length
    else:
        rail_min, rail_max = -1.5, 1.5
    if gantry_wheel_y is None:
        gantry_wheel_y = -0.136
    shift_y = _center_contact_in_bounds(
        rail_min, rail_max, gantry_wheel_y, x_travel)
    return (0.0, shift_y, 0.0), rail_min, rail_max


def compute_y_axis_home_shift(
        beam_x_min, beam_x_max, cross_slide_wheel_x, y_ref_x,
        y_travel=1.3):
    """
    Compute y_axis_joint's home-anchor <origin> X (see main()'s call site).

    Same class of bug as x_axis_joint (see compute_x_axis_home_shift):
    y_axis_joint's <origin> was set to cross_slide_plate's raw CAD
    position outright, so "home" was wherever the CAD snapshot happened
    to place it rather than a physical rail end -- driving the full
    1.3 m of Y travel from there runs the cross-slide off the end of
    the gantry beam it rides on. Unlike X_AXIS (whose parts use their
    raw positions directly, offset (0,0,0)), Y_AXIS's per-part local
    coordinates are already correctly re-centered around
    cross_slide_plate elsewhere in main(), so only the joint origin's
    X needs correcting here -- by an amount relative to y_ref_x
    (cross_slide_plate's own raw X, already baked into every Y_AXIS
    part's local coordinates), not the wheel's raw position outright.

    beam_x_min/beam_x_max is the raw-X extent of every X_AXIS part (the
    gantry beam the cross-slide rides on has no separately-named rail
    part the way X_AXIS's rails do, so the beam's own full footprint is
    the physical bound). cross_slide_wheel_x is v_wheel's raw joint-origin
    X (one of the cross-slide's own contact wheels riding the beam).
    All three fall back to a verified constant if missing from this
    export. y_travel is y_axis_joint's declared travel range, in meters.

    Returns the X to use for y_axis_joint's <origin>, plus the
    beam_x_min/beam_x_max bounds it computed (for logging).
    """
    if beam_x_min is None or beam_x_max is None:
        beam_x_min, beam_x_max = -0.79025, 0.7097
    if cross_slide_wheel_x is None:
        cross_slide_wheel_x = -0.26046
    shift = _center_contact_in_bounds(
        beam_x_min, beam_x_max, cross_slide_wheel_x, y_travel)
    return y_ref_x + shift, beam_x_min, beam_x_max


# World Z of the bed/soil surface's top face: soil mesh origin z=-0.3,
# mesh-local vertex extent [0, 0.275] (verified via STL vertex extent,
# same method as compute_x_axis_home_shift's rail_half_length) -> top
# face at -0.3 + 0.275 = -0.025. supporting_infrastructure/BASE parts
# use their raw CAD Z directly (offset None), so this is already in the
# same frame as every other raw Z value main() works with.
BED_SURFACE_Z = -0.025


def compute_z_axis_home_shift(
        z_axis_min_raw_z, z_ref_z, z_travel=0.4,
        bed_surface_z=BED_SURFACE_Z):
    """
    Compute the Z shift to add to z_axis_joint's home <origin>.

    Same class of bug as x_axis_joint/y_axis_joint (see
    compute_x_axis_home_shift): z_ref_xyz anchors home (Z=0, the upper
    limit) to z_axis_motor_mount's raw CAD position, which turned out to
    leave the toolhead's lowest point (the downward-facing camera, by a
    comfortable margin the lowest of any Z_AXIS part -- mounted low
    specifically so it has an unobstructed view of the bed) only ~0.07 m
    above the bed surface *before* any downward travel. Driving the full
    0.4 m of Z travel from there pushes the camera about 0.33 m *below*
    the bed surface -- clipping straight through it.

    Unlike X_AXIS/Y_AXIS, Z's physical constraint is one-sided (there's
    no opposing "far wall" to center between -- just "don't go through
    the bed"), so rather than centering with margin, this anchors the
    *lower* limit (Z=-z_travel, fully down) to touch the bed surface
    exactly, matching the real machine's function (planting/watering
    tools need to reach the soil, not stop short of it).

    z_axis_min_raw_z is the raw joint-origin Z of whichever Z_AXIS part
    sits lowest (tracked across all of them in main(), not one named
    part, since nothing plays the clean single-contact-point role
    gantry_wheel_plate/v_wheel do for X/Y here). z_ref_z is
    z_axis_motor_mount's own raw Z. Both fall back to a verified
    constant if the export is missing data. z_travel is z_axis_joint's
    declared travel magnitude (0.4), always applied downward here.

    Returns the shift to add to z_joint_origin_xyz's Z component.
    """
    if z_axis_min_raw_z is None:
        z_axis_min_raw_z = 0.046325
    if z_ref_z is None:
        z_ref_z = 0.968825
    lowest_local_z = z_axis_min_raw_z - z_ref_z
    z_ref_shifted = bed_surface_z - lowest_local_z + z_travel
    return z_ref_shifted - z_ref_z


def new_inertial(mass, ixx, iyy, izz, xyz=(0, 0, 0), rpy=(0, 0, 0)):
    """Create an <inertial> element with mass and inertia values."""
    iv = new_element('inertial')
    iv.append(new_origin(xyz, rpy))
    iv.append(new_element('mass', value=str(mass)))
    iv.append(
        new_element('inertia', ixx=str(ixx), ixy='0', ixz='0',
                    iyy=str(iyy), iyz='0', izz=str(izz))
    )
    return iv


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    """Read the detailed URDF and generate a simplified 3-axis URDF."""
    print('=' * 70)
    print('  FarmBot Genesis URDF Generator')
    print('=' * 70)

    # 1. Determine source file
    if os.path.exists(ORIGINAL_URDF) and not os.path.exists(DETAILED_URDF):
        print(f'[INFO] First run: backing up original to {DETAILED_URDF}')
        shutil.copy2(ORIGINAL_URDF, DETAILED_URDF)

    if os.path.exists(DETAILED_URDF):
        source_urdf = DETAILED_URDF
        print(f'[INFO] Reading from detailed backup: {DETAILED_URDF}')
    elif os.path.exists(ORIGINAL_URDF):
        source_urdf = ORIGINAL_URDF
        print(f'[INFO] Reading from original: {ORIGINAL_URDF}')
    else:
        print('[ERROR] No source URDF found!')
        sys.exit(1)

    # 2. Parse the source URDF
    print(f'[INFO] Parsing {source_urdf} ...')
    tree = ET.parse(source_urdf)
    root = tree.getroot()

    # Gather link data:
    #   link_name -> (inertial, visual_elements, collision_elements)
    link_map = {}
    for link_elem in root.findall('link'):
        name = link_elem.get('name')
        visuals = []
        collisions = []
        inertial_elem = link_elem.find('inertial')
        for v in link_elem.findall('visual'):
            visuals.append(v)
        for c in link_elem.findall('collision'):
            collisions.append(c)
        link_map[name] = {
            'inertial': (
                deepcopy(inertial_elem) if inertial_elem is not None
                else None
            ),
            'visuals': [deepcopy(v) for v in visuals],
            'collisions': [deepcopy(c) for c in collisions],
        }

    # Gather joint data: child_link -> (parent_link, origin_xyz, origin_rpy)
    joint_map = {}
    for joint_elem in root.findall('joint'):
        child = joint_elem.find('child').get('link')
        parent = joint_elem.find('parent').get('link')
        origin_elem = joint_elem.find('origin')
        if origin_elem is not None:
            xyz, rpy = parse_origin(origin_elem)
        else:
            xyz, rpy = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        joint_map[child] = (parent, xyz, rpy)

    print(f'[INFO] Found {len(link_map)} links, {len(joint_map)} joints')

    # 3. Categorize links
    categories = {
        'BASE': [], 'X_AXIS': [], 'Y_AXIS': [], 'Z_AXIS': [],
    }
    onshape_categories = load_onshape_categories()
    if not onshape_categories:
        print(
            '[WARN] onshape_part_categories.json not found -- every part '
            'will fall back to name-keyword guessing. Re-run '
            'scripts/build_onshape_categories.py against the Onshape '
            'source to regenerate it.'
        )
    fallback_used = []
    excluded_count = 0

    # Reference origins for axis links
    # These are the joint origins of representative parts that sit at the
    # "base" of each axis in the world frame relative to
    # supporting_infrastructure.
    y_ref_xyz = None   # cross_slide_plate joint origin
    z_ref_xyz = None   # z_axis_motor_mount joint origin
    rail_segment_ys = []   # track_extrusion joint origins (rail centers)
    gantry_wheel_y = None  # gantry_wheel_plate joint origin
    beam_x_min = None  # raw-X extent of every X_AXIS part (gantry beam)
    beam_x_max = None
    cross_slide_wheel_x = None  # v_wheel joint origin (cross-slide wheel)
    z_axis_min_raw_z = None  # lowest raw-Z of any Z_AXIS part (toolhead)

    for link_name in sorted(link_map.keys()):
        if link_name == 'base_link':
            categories['BASE'].append(link_name)
            continue
        if link_name == PREFIX:
            categories['BASE'].append(link_name)
            continue

        part_name = extract_part_name(link_name)

        # Both x_axis_belt and the Y/Z-destined cables (motor_cable___y__,
        # encoder_cable___y__, utm_cable___y__, vacuum_pump_cable___y__,
        # the '___zy__' pair) were once forced off their real CAD
        # subassembly and onto whichever axis they functionally terminate
        # at, on the reasoning that a flexible connector's CAD grouping
        # reflects harness/BOM organization, not which axis it needs to
        # visually travel with. Tried and reverted: each of those target
        # axes (X/Y/Z) needed its own home position corrected away from
        # the raw CAD snapshot to keep its *rigid* structure within
        # physical bounds (see compute_x_axis_home_shift() and friends),
        # and a single rigid mesh capturing one static loop/cable shape
        # -- drawn assuming the *old*, unshifted position -- visibly
        # stretches/pokes out once the frame it's rigidly attached to
        # moves away from that snapshot. The real subassembly value is
        # trusted as-is for every part now; it is what every one of
        # these overrides ultimately reverted back to.
        if part_name in onshape_categories:
            cat = onshape_categories[part_name]
        else:
            cat = categorize_part(part_name)
            fallback_used.append(part_name)

        if cat == 'EXCLUDE':
            # Not part of the assembled machine (shipping packaging,
            # spare tools, a loose calibration card, ...).
            excluded_count += 1
            continue

        # Track reference origins
        if cat in ('Y_AXIS', 'Z_AXIS') and link_name in joint_map:
            # Check for specific reference parts
            if 'cross_slide_plate' in part_name and y_ref_xyz is None:
                y_ref_xyz = joint_map[link_name][1]
            if 'z_axis_motor_mount' in part_name and z_ref_xyz is None:
                z_ref_xyz = joint_map[link_name][1]
        if (cat == 'BASE' and part_name.startswith('track_extrusion')
                and link_name in joint_map):
            rail_segment_ys.append(joint_map[link_name][1][1])
        if (cat == 'X_AXIS' and part_name == 'gantry_wheel_plate'
                and gantry_wheel_y is None and link_name in joint_map):
            gantry_wheel_y = joint_map[link_name][1][1]
        if cat == 'X_AXIS' and link_name in joint_map:
            part_x = joint_map[link_name][1][0]
            beam_x_min = part_x if beam_x_min is None else min(
                beam_x_min, part_x)
            beam_x_max = part_x if beam_x_max is None else max(
                beam_x_max, part_x)
        if (cat == 'Y_AXIS' and part_name == 'v_wheel'
                and cross_slide_wheel_x is None and link_name in joint_map):
            cross_slide_wheel_x = joint_map[link_name][1][0]
        if cat == 'Z_AXIS' and link_name in joint_map:
            part_z = joint_map[link_name][1][2]
            z_axis_min_raw_z = part_z if z_axis_min_raw_z is None else min(
                z_axis_min_raw_z, part_z)

        categories[cat].append(link_name)

    print(f'[INFO] Excluded {excluded_count} part(s) not in the '
          f'assembled machine (packaging / spares / accessories)')
    if fallback_used:
        preview = fallback_used[:10]
        print(
            f'[WARN] {len(fallback_used)} part(s) missing from '
            f'onshape_part_categories.json, categorized by keyword '
            f'fallback instead: {preview}'
            + (' ...' if len(fallback_used) > 10 else '')
        )

    # Compute z_axis_joint origin in y_axis_link frame
    if y_ref_xyz is None:
        y_ref_xyz = (-0.39125, -0.2225, 0.516325)
    if z_ref_xyz is None:
        z_ref_xyz = (-0.33625, -0.2335, 0.968825)

    z_joint_origin_xyz = sub_xyz(z_ref_xyz, y_ref_xyz)

    x_home_shift_xyz, rail_min, rail_max = compute_x_axis_home_shift(
        rail_segment_ys, gantry_wheel_y)

    y_home_x, beam_x_min, beam_x_max = compute_y_axis_home_shift(
        beam_x_min, beam_x_max, cross_slide_wheel_x, y_ref_xyz[0])
    y_joint_origin_xyz = (y_home_x, y_ref_xyz[1], y_ref_xyz[2])

    z_home_shift = compute_z_axis_home_shift(z_axis_min_raw_z, z_ref_xyz[2])
    z_joint_origin_xyz = (
        z_joint_origin_xyz[0], z_joint_origin_xyz[1],
        z_joint_origin_xyz[2] + z_home_shift)

    print('[INFO] Reference origins:')
    print(f'       y_axis_link (global): {fmt_xyz(y_ref_xyz)}')
    print(f'       z_axis_link (global): {fmt_xyz(z_ref_xyz)}')
    print(
        f'       z_axis_joint (in y_axis_link, bed-clearance shifted): '
        f'{fmt_xyz(z_joint_origin_xyz)}'
    )
    print(
        f'       x_axis_joint home shift (rail {rail_min:.3f} to '
        f'{rail_max:.3f} m): {fmt_xyz(x_home_shift_xyz)}'
    )
    print(
        f'       y_axis_joint home shift (beam {beam_x_min:.3f} to '
        f'{beam_x_max:.3f} m): {fmt_xyz(y_joint_origin_xyz)}'
    )

    counts = {k: len(v) for k, v in categories.items()}
    print(f'[INFO] Link counts: {counts}')

    # 4. Build new URDF
    new_root = ET.Element('robot', name='farmbot_genesis')
    new_root.text = '\n  '

    # --- base_link (dummy) ---
    # Deliberately massless: KDL does not support inertia on the root
    # link, and the fixed child links carry the real mass.
    link_base = ET.SubElement(new_root, 'link', name='base_link')
    link_base.append(ET.Comment(' Dummy base link (massless root) '))
    link_base.tail = '\n\n  '

    # --- supporting_infrastructure ---
    link_support = ET.SubElement(
        new_root, 'link', name='supporting_infrastructure')
    link_support.append(ET.Comment(
        ' Stationary infrastructure + base parts + common hardware '))
    link_support.tail = '\n\n  '

    sup_mass = 30.0
    sup_inertial = new_inertial(sup_mass, 5.0, 5.0, 5.0)
    link_support.append(sup_inertial)

    # --- x_axis_link ---
    x_mass = 15.0
    link_x = ET.SubElement(new_root, 'link', name='x_axis_link')
    link_x.append(ET.Comment(' Gantry / X-axis moving assembly '))
    link_x.tail = '\n\n  '
    # Approximated as a slender beam along Y (the gantry main beam);
    # values keep the inertia tensor physically consistent
    # (each principal moment <= sum of the other two).
    x_inertial = new_inertial(x_mass, 2.0, 0.1, 2.0)
    link_x.append(x_inertial)

    # --- y_axis_link ---
    y_mass = 5.0
    link_y = ET.SubElement(new_root, 'link', name='y_axis_link')
    link_y.append(ET.Comment(' Cross-slide / Y-axis moving assembly '))
    link_y.tail = '\n\n  '
    # Compact cross-slide, approximated as a ~0.3 m box.
    y_inertial = new_inertial(y_mass, 0.06, 0.05, 0.05)
    link_y.append(y_inertial)

    # --- z_axis_link ---
    z_mass = 3.0
    link_z = ET.SubElement(new_root, 'link', name='z_axis_link')
    link_z.append(ET.Comment(' Toolhead / Z-axis moving assembly '))
    link_z.tail = '\n\n  '
    # Approximated as a slender vertical column (~1 m along Z).
    z_inertial = new_inertial(z_mass, 0.25, 0.25, 0.01)
    link_z.append(z_inertial)

    # Map category to target link element
    cat_to_link = {
        'BASE': link_support,
        'X_AXIS': link_x,
        'Y_AXIS': link_y,
        'Z_AXIS': link_z,
    }

    # Which links need offset subtraction?
    #   X_AXIS: offset = joint_xyz          (same frame as base)
    #   Y_AXIS: offset = joint_xyz - y_ref
    #   Z_AXIS: offset = joint_xyz - z_ref
    cat_offsets = {
        'BASE': None,
        'X_AXIS': (0, 0, 0),
        'Y_AXIS': y_ref_xyz,
        'Z_AXIS': z_ref_xyz,
    }

    # Build the combined links
    for cat in ['BASE', 'X_AXIS', 'Y_AXIS', 'Z_AXIS']:
        target_link = cat_to_link[cat]
        offset_ref = cat_offsets.get(cat)

        for link_name in categories[cat]:
            if link_name in ('base_link', PREFIX):
                continue

            part_name = extract_part_name(link_name)
            info = link_map[link_name]
            parent, j_xyz, j_rpy = joint_map.get(
                link_name, (None, (0, 0, 0), (0, 0, 0))
            )

            # Compute local xyz in the axis link frame
            if offset_ref is not None:
                local_xyz = sub_xyz(j_xyz, offset_ref)
            else:
                local_xyz = j_xyz

            # Each part's visual gets its own link, fixed-jointed to the
            # axis link, rather than being appended directly as one of
            # that axis link's many <visual> elements.
            #
            # RViz's RobotModel display only actually applies the FIRST
            # <visual>'s <material> to an entire <link> -- every other
            # visual in that same link renders using that same first
            # color regardless of its own <material> tag. Confirmed by
            # direct test (a link with red/green/blue box visuals
            # renders all three red) and by every axis link's *entire*
            # mesh set rendering as a flat shade of grey that exactly
            # matches its own alphabetically-first part's color. With
            # ~100-570 parts consolidated onto each of 4 links, this
            # silently hid every color but four. Collision stays on the
            # axis link directly (collision has no material/rendering
            # concern, and simplify_collisions.py needs it there to
            # compute the axis link's bounding box).
            if info['visuals']:
                part_link_name = f"{target_link.get('name')}__{part_name}"
                part_link = ET.SubElement(
                    new_root, 'link', name=part_link_name)
                part_link.tail = '\n  '

                for vis in info['visuals']:
                    clone = deepcopy(vis)
                    orig_elem = clone.find('origin')
                    if orig_elem is not None:
                        v_xyz, v_rpy = parse_origin(orig_elem)
                        combined_xyz = add_xyz(local_xyz, v_xyz)
                        combined_rpy = (
                            j_rpy if not is_near_zero_rpy(j_rpy) else v_rpy
                        )
                        orig_elem.set('xyz', fmt_xyz(combined_xyz))
                        orig_elem.set('rpy', fmt_rpy(combined_rpy))
                    else:
                        orig_elem = new_origin(local_xyz, j_rpy)
                        clone.insert(0, orig_elem)
                    part_link.append(clone)

                part_joint = ET.SubElement(
                    new_root, 'joint',
                    name=f'{part_link_name}_fixed', type='fixed')
                part_joint.tail = '\n  '
                part_joint.append(new_origin((0, 0, 0), (0, 0, 0)))
                pe = ET.SubElement(
                    part_joint, 'parent', link=target_link.get('name'))
                pe.tail = '\n    '
                ce = ET.SubElement(part_joint, 'child', link=part_link_name)
                ce.tail = '\n  '

            for col in info['collisions']:
                clone = deepcopy(col)
                orig_elem = clone.find('origin')
                if orig_elem is not None:
                    v_xyz, v_rpy = parse_origin(orig_elem)
                    combined_xyz = add_xyz(local_xyz, v_xyz)
                    combined_rpy = (
                        j_rpy if not is_near_zero_rpy(j_rpy) else v_rpy
                    )
                    orig_elem.set('xyz', fmt_xyz(combined_xyz))
                    orig_elem.set('rpy', fmt_rpy(combined_rpy))
                else:
                    orig_elem = new_origin(local_xyz, j_rpy)
                    clone.insert(0, orig_elem)
                target_link.append(clone)

    # --- Joints ---

    # base_link → supporting_infrastructure (fixed)
    j_base_support = ET.SubElement(
        new_root, 'joint',
        name='base_to_supporting_infrastructure',
        type='fixed',
    )
    j_base_support.tail = '\n\n  '
    j_base_support.append(ET.Comment(' Base to stationary infrastructure '))
    j_base_support.append(new_origin((0, 0, 0), (0, 0, 0)))
    parent_elem = ET.SubElement(j_base_support, 'parent', link='base_link')
    parent_elem.tail = '\n    '
    child_elem = ET.SubElement(
        j_base_support, 'child', link='supporting_infrastructure')
    child_elem.tail = '\n  '

    # base_link → x_axis_joint (prismatic)
    j_x = ET.SubElement(
        new_root, 'joint',
        name='x_axis_joint',
        type='prismatic',
    )
    j_x.tail = '\n\n  '
    j_x.append(ET.Comment(' Gantry X-axis (along tracks) '))
    j_x.append(new_origin(x_home_shift_xyz, (0, 0, 0)))
    parent_elem = ET.SubElement(j_x, 'parent', link='base_link')
    parent_elem.tail = '\n    '
    child_elem = ET.SubElement(j_x, 'child', link='x_axis_link')
    child_elem.tail = '\n    '
    # The rails (supporting_infrastructure's track_extrusion parts) run
    # along raw-CAD Y, not X: their positions span ~4.9 m in Y vs. only
    # ~1.77 m in X (docs/DESIGN.md). "Along the tracks" -- this joint's
    # 2.7 m of travel -- must therefore move along the CAD frame's Y
    # axis, not X, or the gantry drives off the side of the rails
    # instead of along them.
    j_x.append(new_element('axis', xyz='0 1 0'))
    j_x.append(new_limit(effort=1000, velocity=0.1, lower=0, upper=2.7))
    j_x.append(ET.Comment(' 0 to 2.7 m (verified against CAD assembly) '))

    # x_axis_link → y_axis_joint (prismatic)
    j_y = ET.SubElement(
        new_root, 'joint',
        name='y_axis_joint',
        type='prismatic',
    )
    j_y.tail = '\n\n  '
    j_y.append(ET.Comment(' Cross-slide Y-axis (along gantry beam) '))
    j_y.append(new_origin(y_joint_origin_xyz, (0, 0, 0)))
    parent_elem = ET.SubElement(j_y, 'parent', link='x_axis_link')
    parent_elem.tail = '\n    '
    child_elem = ET.SubElement(j_y, 'child', link='y_axis_link')
    child_elem.tail = '\n    '
    # The gantry beam (X_AXIS parts) bridges the ~1.77 m gap between the
    # two rails along raw-CAD X, and this joint's reference part
    # (cross_slide_plate) sits at the beam's own resting Y -- so the
    # cross-slide's 1.3 m of travel "along the gantry beam" moves along
    # the CAD frame's X axis, not Y (the mirror image of x_axis_joint's
    # fix above).
    j_y.append(new_element('axis', xyz='1 0 0'))
    j_y.append(new_limit(effort=1000, velocity=0.1, lower=0, upper=1.3))
    j_y.append(ET.Comment(' 0 to 1.3 m (verified against CAD assembly) '))

    # y_axis_link → z_axis_joint (prismatic)
    j_z = ET.SubElement(
        new_root, 'joint',
        name='z_axis_joint',
        type='prismatic',
    )
    j_z.tail = '\n\n  '
    j_z.append(ET.Comment(' Toolhead Z-axis (vertical) '))
    j_z.append(new_origin(z_joint_origin_xyz, (0, 0, 0)))
    parent_elem = ET.SubElement(j_z, 'parent', link='y_axis_link')
    parent_elem.tail = '\n    '
    child_elem = ET.SubElement(j_z, 'child', link='z_axis_link')
    child_elem.tail = '\n    '
    j_z.append(new_element('axis', xyz='0 0 1'))
    j_z.append(new_limit(effort=500, velocity=0.02, lower=-0.4, upper=0))
    j_z.append(ET.Comment(' -0.4 to 0 m (downward, leadscrew ~5x slower) '))

    # z_axis_link → tool_link (fixed, end-effector frame)
    link_tool = ET.SubElement(new_root, 'link', name='tool_link')
    link_tool.tail = '\n\n  '
    link_tool.append(ET.Comment(
        ' End-effector reference frame (URDF requires inertial) '))
    tool_inertial = new_inertial(0.1, 0.001, 0.001, 0.001)
    link_tool.append(tool_inertial)

    j_tool = ET.SubElement(
        new_root, 'joint',
        name='joint_tool',
        type='fixed',
    )
    j_tool.tail = '\n\n  '
    j_tool.append(ET.Comment(' UTM tool mount (end-effector) '))
    j_tool.append(new_origin((0, 0, 0), (0, 0, 0)))
    parent_elem = ET.SubElement(j_tool, 'parent', link='z_axis_link')
    parent_elem.tail = '\n    '
    child_elem = ET.SubElement(j_tool, 'child', link='tool_link')
    child_elem.tail = '\n  '

    # 5. Write output
    indent_xml(new_root)
    tree = ET.ElementTree(new_root)
    tree.write(
        OUTPUT_URDF,
        encoding='unicode',
        xml_declaration=False,
    )

    # Fix mesh paths: package://assets/ -> .../farmbot_description/assets/
    with open(OUTPUT_URDF, 'r') as f:
        content = f.read()
    content = content.replace(
        'package://assets/', 'package://farmbot_description/assets/')
    with open(OUTPUT_URDF, 'w') as f:
        f.write(content)

    print(f'[INFO] Wrote kinematic URDF to {OUTPUT_URDF}')
    print(f'[INFO] Original preserved at {DETAILED_URDF}')
    print('[DONE]')


if __name__ == '__main__':
    main()
