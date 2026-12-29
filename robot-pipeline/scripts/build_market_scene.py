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
# This software belongs to the Intellectual Property of Motphys. Use of this software is subject to
# the terms and conditions in the license file accompanying. You may not use this software except
# in compliance with the license file.

"""Build a tidy five-bay shelf aisle from the pinned internal asset snapshot."""

import copy
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

DEST = Path(__file__).resolve().parents[1] / "assets/objects/market/mjcf/market"
RESOURCES = Path("resources/src/indoor_assets")
SOURCE = DEST / RESOURCES / "source"
SHELF = "jiazi_shelf_33_01"
GOODS = ("drink_pepsi", "drink_sprite", "drink_wahaha", "drink_tea_green", "food_aoliao", "food_lays_pack")


def import_asset(name, asset_node):
    source = ET.parse(SOURCE / f"{name}.xml").getroot()
    assets = copy.deepcopy(source.find("asset"))
    names = {e.get("name"): f"{name}__{e.get('name')}" for e in assets if e.get("name")}
    for node in assets.iter():
        for key in ("name", "texture", "material", "mesh"):
            if node.get(key) in names:
                node.set(key, names[node.get(key)])
        if node.get("file"):
            folder = "meshes" if node.tag == "mesh" else "textures"
            node.set("file", str(RESOURCES / folder / f"{name}__{node.get('file')}"))
    asset_node.extend(assets)
    defaults = {}

    def read_defaults(node, inherited):
        values = dict(inherited)
        geom = node.find("geom")
        if geom is not None:
            values.update(geom.attrib)
        defaults[node.get("class", "")] = values
        for child in node.findall("default"):
            read_defaults(child, values)

    read_defaults(source.find("default"), {})
    body = copy.deepcopy(source.find("worldbody/body"))
    for geom in body.iter("geom"):
        attrs = {**defaults[geom.get("class", "")], **geom.attrib}
        attrs.pop("class", None)
        visual = attrs.get("contype") == "0" and attrs.get("conaffinity") == "0"
        attrs.update(contype="0" if visual else "2", conaffinity="0" if visual else "3")
        if not visual:
            attrs["rgba"] = "1 1 1 0"
        for key in ("mesh", "material"):
            if key in attrs:
                attrs[key] = names[attrs[key]]
        geom.attrib.clear()
        geom.attrib.update(attrs)
    return body


def build():
    root = ET.Element("mujoco", model="stocked_market")
    assets = ET.SubElement(root, "asset")
    templates = {name: import_asset(name, assets) for name in (SHELF, *GOODS)}
    world = ET.SubElement(root, "worldbody")
    # Shelf +X is the bay width; its front (-Y) faces the robot along world -X.
    rotation = f"{math.sqrt(0.5)} 0 0 {-math.sqrt(0.5)}"
    shelf_height = 0.003
    shelf_template = templates[SHELF]
    for joint in shelf_template.findall("joint"):
        shelf_template.remove(joint)
    surfaces = sorted(
        float(g.get("pos").split()[2]) + float(g.get("size").split()[2])
        for g in shelf_template.findall("geom")
        if g.get("type") == "box"
        and float(g.get("size").split()[0]) > 0.3
        and float(g.get("size").split()[1]) > 0.12
        and float(g.get("size").split()[2]) < 0.02
    )
    if len(surfaces) != 5:
        raise ValueError("the pinned shelf must have five horizontal support surfaces")
    index = 0
    for bay, center_y in enumerate((-1.68, -0.84, 0.0, 0.84, 1.68)):
        shelf = copy.deepcopy(shelf_template)
        shelf.set("name", f"shelf_{bay}")
        shelf.set("pos", f"1.35 {center_y} {shelf_height}")
        shelf.set("quat", rotation)
        world.append(shelf)
        for level, surface in enumerate(surfaces):
            # Each bay is a product zone; the last bay separates snacks by level.
            kind = GOODS[bay] if bay < 4 else GOODS[4 + level % 2]
            meta = json.loads((SOURCE / f"{kind}.json").read_text())
            # Keep wide packets apart; center the other products clear of the uprights.
            half_spacing = 0.18 if kind == "food_lays_pack" else 0.12
            for lateral_offset in (-half_spacing, half_spacing):
                product = copy.deepcopy(templates[kind])
                product.set("name", f"product_{index:02d}")
                product.set(
                    "pos",
                    f"1.31 {center_y - lateral_offset} {shelf_height + surface - meta['bounding_box_min'][2] + 0.002}",
                )
                product.set("quat", rotation)
                for node in product.iter():
                    if node is not product and node.get("name"):
                        node.set("name", f"product_{index:02d}__{node.get('name')}")
                world.append(product)
                index += 1
    ET.indent(root)
    ET.ElementTree(root).write(DEST / "market.xml", encoding="unicode", xml_declaration=True)


if __name__ == "__main__":
    build()
