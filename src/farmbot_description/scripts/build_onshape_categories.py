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
Regenerate onshape_part_categories.json from the live Onshape assembly.

generate_urdf.py classifies each part into BASE/X_AXIS/Y_AXIS/Z_AXIS by
looking up onshape_part_categories.json -- a part-name -> axis mapping
derived from which named subassembly (Gantry / Cross-Slide / Z-Axis /
Tracks / Supporting Infrastructure / Loaded Toolbays / Loaded X-Axis
Cable Carrier) each part actually sits in in the real Onshape document,
not guessed from its name or CAD position (both were tried first and
both put real parts on the wrong axis -- see docs/DESIGN.md).

Requires `pip install onshape-to-robot` and Onshape API credentials
(ONSHAPE_API / ONSHAPE_ACCESS_KEY / ONSHAPE_SECRET_KEY) with read
access to the target document -- this is external tooling this
repository cannot run on its own, same as generate_urdf.py's own
detailed-URDF export. Run this only after re-exporting
farmbot_genesis_detailed.urdf from the same document/version, so the
part names in both files line up.

Usage:
    export ONSHAPE_API=... ONSHAPE_ACCESS_KEY=... ONSHAPE_SECRET_KEY=...
    python3 build_onshape_categories.py \
        --url "https://cad.onshape.com/documents/<doc>/v/<version>/e/<element>"
"""

import argparse
from collections import Counter
import json
import os
import tempfile

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OUTPUT_PATH = os.path.join(SCRIPT_DIR, 'onshape_part_categories.json')

# Real Onshape subassembly name -> axis this repo's model uses. Anything
# not listed here (there should be nothing new; print a warning if there
# is) falls back to BASE.
SUBASSEMBLY_CATEGORY = {
    'Gantry <1>': 'X_AXIS',
    'Loaded X-Axis Cable Carrier <1>': 'X_AXIS',
    'Cross-Slide <1>': 'Y_AXIS',
    'Z-Axis <1>': 'Z_AXIS',
    'Tracks <1>': 'BASE',
    'Supporting Infrastructure <1>': 'BASE',
    # The idle-tool storage rack (has the physical toolbay holder in
    # it) -- static, not the currently-mounted tool. The Z-Axis
    # subassembly already carries the UTM mount + camera, which is
    # everything that actually moves with Z.
    'Loaded Toolbays <1>': 'BASE',
    # Not part of the assembled machine at all.
    'Post-Assembly Extra Parts <1>': 'EXCLUDE',
    'Packed Kit - Genesis v1.8 <1>': 'EXCLUDE',
    'Camera Calibration Card w/ Backing <1>': 'EXCLUDE',
}


def build(config_dir: str) -> dict:
    """Return {part_name: category} built from the assembly at config_dir."""
    # Imported lazily: only needed when actually regenerating, and the
    # package isn't a runtime/exec dependency of any node.
    from onshape_to_robot.config import Config
    from onshape_to_robot.robot_builder import RobotBuilder

    config = Config(config_dir, safe=False)

    link_to_paths = []  # (unique_part_name, occurrence path)
    original_add_part = RobotBuilder.add_part

    def patched_add_part(self, occurrence):
        before = len(self.robot.links[-1].parts)
        result = original_add_part(self, occurrence)
        after = len(self.robot.links[-1].parts)
        # add_part returns early without appending for suppressed parts
        # / parts with no partId -- only record real additions. The
        # appended Part's .name is the unique_part_name that becomes
        # the link-name suffix once ProcessorFixedLinks splits
        # {link.name}_{part.name} into separate per-part links.
        if after > before:
            part_name = self.robot.links[-1].parts[-1].name
            link_to_paths.append((part_name, occurrence.get('path', [])))
        return result

    RobotBuilder.add_part = patched_add_part
    try:
        builder = RobotBuilder(config)
    finally:
        RobotBuilder.add_part = original_add_part

    id_to_name = {
        inst['id']: inst['name']
        for inst in builder.assembly.assembly_data['rootAssembly'].get(
            'instances', [])
    }

    categories = {}
    conflicts = []
    unmatched = set()
    for part_name, path in link_to_paths:
        if not path:
            continue
        subassembly_name = id_to_name.get(path[0])
        if subassembly_name not in SUBASSEMBLY_CATEGORY:
            unmatched.add(subassembly_name)
            category = 'BASE'
        else:
            category = SUBASSEMBLY_CATEGORY[subassembly_name]
        if part_name in categories and categories[part_name] != category:
            conflicts.append((part_name, categories[part_name], category))
        categories[part_name] = category

    if unmatched:
        print(f'[WARN] Unrecognised top-level subassembly name(s), '
              f'defaulted to BASE: {sorted(unmatched)}')
    if conflicts:
        print(f'[WARN] {len(conflicts)} part(s) appeared in more than '
              f'one subassembly with different categories (kept the '
              f'last one seen): {conflicts[:5]}')

    return categories


def main() -> None:
    """Entry point: build and write onshape_part_categories.json."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--url', required=True,
        help='Onshape document/version/element URL, e.g. '
             'https://cad.onshape.com/documents/<doc>/v/<version>/e/<elem>')
    args = parser.parse_args()

    print('=' * 70)
    print('  FarmBot Genesis Onshape Category Builder')
    print('=' * 70)

    with tempfile.TemporaryDirectory() as tmp_dir:
        config_path = os.path.join(tmp_dir, 'config.json')
        with open(config_path, 'w') as f:
            json.dump({'url': args.url, 'outputFormat': 'urdf'}, f)

        print(f'[INFO] Building robot from {args.url} ...')
        categories = build(tmp_dir)

    print(f'[INFO] {len(categories)} parts categorized')
    print(f'[INFO] Distribution: {Counter(categories.values())}')

    with open(OUTPUT_PATH, 'w') as f:
        json.dump(categories, f, indent=2, sort_keys=True)
    print(f'[DONE] Wrote {OUTPUT_PATH}')


if __name__ == '__main__':
    main()
