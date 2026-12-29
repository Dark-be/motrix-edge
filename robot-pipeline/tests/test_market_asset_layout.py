# Confidential Information of Motphys. Not for disclosure or distribution without Motphys's prior
# written consent.
#
# This software contains code, techniques and know-how which is confidential and proprietary to
# Motphys.
#
# Product and Trade Secret source code contains trade secrets of Motphys.
#
# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
#
# This software belongs to the Intellectual Property of Motphys. Use of this software is subject
# to the terms and conditions in the license file accompanying. You may not use this software
# except in compliance with the license file.

"""Check that stocked products remain clear of shelf uprights after placement jitter."""

import json
import xml.etree.ElementTree as ET
from pathlib import Path

MARKET = Path(__file__).resolve().parents[1] / "assets/objects/market/mjcf/market"
SOURCE = MARKET / "resources/src/indoor_assets/source"
MAX_JITTER_M = 0.05


def test_drinks_and_cups_clear_uprights_with_full_jitter():
    world = ET.parse(MARKET / "market.xml").getroot().find("worldbody")
    shelf = world.find("body[@name='shelf_2']")
    uprights = [
        geom for geom in shelf.findall("geom") if geom.get("type") == "box" and float(geom.get("size").split()[1]) > 0.5
    ]
    post_center = min(abs(float(geom.get("pos").split()[0])) for geom in uprights)
    post_half_width = max(float(geom.get("size").split()[2]) for geom in uprights)

    for bay, kind in enumerate(("drink_pepsi", "drink_sprite", "drink_wahaha", "drink_tea_green", "food_aoliao")):
        bbox = json.loads((SOURCE / f"{kind}.json").read_text())
        product_half_width = max(abs(bbox["bounding_box_min"][0]), abs(bbox["bounding_box_max"][0]))
        center_y = float(world.find(f"body[@name='shelf_{bay}']").get("pos").split()[1])
        levels = range(5) if bay < 4 else range(0, 5, 2)
        for level in levels:
            products = [world.find(f"body[@name='product_{bay * 10 + level * 2 + side:02d}']") for side in range(2)]
            offsets = [float(item.get("pos").split()[1]) - center_y for item in products]
            for offset in offsets:
                clearance = post_center - abs(offset) - post_half_width - product_half_width - MAX_JITTER_M
                assert clearance >= 0.03
            separation = abs(offsets[0] - offsets[1]) - 2 * MAX_JITTER_M - 2 * product_half_width
            assert separation >= 0.02
