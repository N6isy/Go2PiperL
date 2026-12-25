from pathlib import Path
import xml.etree.ElementTree as ET

from d1_moveit_config.planning_description import load_planning_description


def _source_urdf() -> Path:
    return (
        Path(__file__).resolve().parents[2]
        / "d1_description"
        / "urdf"
        / "d1_description.urdf"
    )


def _ordinary_collision(root: ET.Element, link_name: str) -> ET.Element:
    link = next(link for link in root.findall("link") if link.attrib["name"] == link_name)
    return next(
        collision
        for collision in link.findall("collision")
        if not collision.attrib.get("name", "").startswith("wrist_camera_")
    )


def test_folded_nonadjacent_pairs_retain_mesh_collision_geometry() -> None:
    root = ET.fromstring(load_planning_description(_source_urdf()))

    for link_name in ("Link1", "Link2", "Link5", "Link6"):
        geometry = _ordinary_collision(root, link_name).find("geometry")
        assert geometry is not None
        mesh = geometry.find("mesh")
        assert mesh is not None
        assert mesh.attrib["filename"].endswith(f"/{link_name}.STL")
        assert geometry.find("box") is None


def test_other_arm_links_still_use_fast_planning_primitives() -> None:
    root = ET.fromstring(load_planning_description(_source_urdf()))

    assert _ordinary_collision(root, "Link3").find("geometry/box") is not None
    assert _ordinary_collision(root, "Link4").find("geometry/box") is not None


def test_named_wrist_camera_collision_boxes_are_preserved() -> None:
    root = ET.fromstring(load_planning_description(_source_urdf()))
    link6 = next(link for link in root.findall("link") if link.attrib["name"] == "Link6")
    camera_collisions = {
        collision.attrib.get("name"): collision
        for collision in link6.findall("collision")
        if collision.attrib.get("name", "").startswith("wrist_camera_")
    }
    assert set(camera_collisions) == {
        "wrist_camera_main_stand_collision",
        "wrist_camera_d435i_collision",
    }
    assert all(
        collision.find("geometry/box") is not None
        for collision in camera_collisions.values()
    )
