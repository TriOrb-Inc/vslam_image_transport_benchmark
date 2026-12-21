from io import BytesIO
import sqlite3
import struct

import pytest
import yaml
from PIL import Image

from benchmark.catalog import BagCatalog, CatalogError


def cdr_string(text, order):
    encoded = text.encode() + b"\0"
    return struct.pack(order + "I", len(encoded)) + encoded


def align4(data):
    return data + bytes(-len(data) % 4)


def cdr_header(order, frame_id):
    encapsulation = b"\x00\x01\x00\x00" if order == "<" else bytes(4)
    return align4(encapsulation + struct.pack(order + "iI", 1, 2) + cdr_string(frame_id, order))


def raw_image(width, height, order="<", frame_id="cam01"):
    data = cdr_header(order, frame_id) + struct.pack(order + "II", height, width)
    data = align4(data + cdr_string("mono8", order) + b"\0")  # is_bigendian
    return data + struct.pack(order + "II", width, width * height) + bytes(width * height)


def test_standalone_bag_without_metadata_is_read_only(tmp_path, make_bag):
    bag = make_bag(tmp_path / "rosbag" / "example.db3")
    before = bag.read_bytes()
    catalog = BagCatalog(tmp_path)
    item, = catalog.list_bags()
    assert item["id"] == "rosbag/example.db3"
    assert item["message_count"] == 4
    assert item["duration_sec"] == 0.05
    assert [topic["message_count"] for topic in item["topics"]] == [2, 1]
    assert [topic["recorded_rate_hz"] for topic in item["topics"]] == [20, None]
    assert all(topic["type"] == "sensor_msgs/msg/Image" for topic in item["topics"])
    assert all(topic[key] is None for topic in item["topics"] for key in ("width", "height", "encoding"))
    assert catalog.resolve(item["id"])[0] == bag
    assert bag.read_bytes() == before
    assert list(bag.parent.iterdir()) == [bag]


@pytest.mark.parametrize("order,frame_id", [("<", "cam01"), (">", "camera2")])
def test_raw_image_info_uses_earliest_timestamp(tmp_path, make_bag, order, frame_id):
    path = make_bag(tmp_path / "raw.db3")
    with sqlite3.connect(path) as db:
        db.execute("UPDATE messages SET data=? WHERE id=1", (raw_image(4, 4),))
        db.execute("UPDATE messages SET timestamp=100, data=? WHERE id=2", (raw_image(13, 7, order, frame_id),))
    bag, = BagCatalog(tmp_path).list_bags()
    topic = bag["topics"][0]
    assert (topic["width"], topic["height"], topic["encoding"]) == (13, 7, "mono8")


@pytest.mark.parametrize("codec,order", [("JPEG", "<"), ("PNG", ">")])
def test_compressed_image_info_uses_encoded_dimensions_and_original_encoding(tmp_path, make_bag, codec, order):
    image = BytesIO()
    Image.new("RGB", (17, 9)).save(image, format=codec)
    pixels = image.getvalue()
    header = cdr_header(order, "cam2") + cdr_string(f"rgb8; {codec.lower()} compressed bgr8", order)
    data = align4(header) + struct.pack(order + "I", len(pixels)) + pixels
    path = make_bag(tmp_path / "compressed.db3")
    with sqlite3.connect(path) as db:
        db.execute("UPDATE topics SET type='sensor_msgs/msg/CompressedImage' WHERE id=2")
        db.execute("UPDATE messages SET data=? WHERE topic_id=2", (data,))
    bag, = BagCatalog(tmp_path).list_bags()
    topic = bag["topics"][1]
    assert (topic["width"], topic["height"], topic["encoding"]) == (17, 9, "rgb8")


@pytest.mark.parametrize("data", [b"", b"\x00\x01\x00\x00" + bytes(8) + b"\xff\xff\xff\xff"])
def test_invalid_cdr_and_empty_topic_leave_image_info_unknown(tmp_path, make_bag, data):
    path = make_bag(tmp_path / "empty.db3")
    with sqlite3.connect(path) as db:
        db.execute("DELETE FROM messages WHERE topic_id=1")
        db.execute("UPDATE messages SET data=? WHERE topic_id=2", (data,))
    bag, = BagCatalog(tmp_path).list_bags()
    assert bag["error"] is None
    assert [topic["message_count"] for topic in bag["topics"]] == [0, 1]
    for topic in bag["topics"]:
        assert (topic["width"], topic["height"], topic["encoding"]) == (None, None, None)


def test_camera_numbers_follow_image_order_independent_of_names_and_topic_ids(tmp_path, make_bag):
    path = make_bag(tmp_path / "sensors.db3")
    with sqlite3.connect(path) as db:
        db.execute("UPDATE topics SET name='/rig/mono' WHERE id=1")
        db.execute("UPDATE topics SET id=8, name='/acquisition/channel_29' WHERE id=2")
        db.execute("UPDATE messages SET topic_id=8 WHERE topic_id=2")
    bag, = BagCatalog(tmp_path).list_bags()
    assert [(topic["camera_number"], topic["name"]) for topic in bag["topics"]] == [
        (1, "/rig/mono"), (2, "/acquisition/channel_29"),
    ]
    assert all(topic["suggested_target"] == topic["name"] for topic in bag["topics"])


def test_split_bag_aggregates_once_and_tracks_updates(tmp_path, make_bag):
    folder = tmp_path / "split"
    make_bag(folder / "record_0.db3")
    make_bag(folder / "record_1.db3", start=2_000_000_000)
    metadata = folder / "metadata.yaml"
    content = {"rosbag2_bagfile_information": {
        "storage_identifier": "sqlite3", "relative_file_paths": ["record_0.db3", "record_1.db3"],
    }}
    metadata.write_text(yaml.safe_dump(content))
    catalog = BagCatalog(tmp_path)
    item, = catalog.list_bags()
    assert item["id"] == "split"
    assert item["message_count"] == 8
    assert item["duration_sec"] == 1.05
    assert [topic["camera_number"] for topic in item["topics"]] == [1, 2]
    assert item["topics"][0]["recorded_rate_hz"] == pytest.approx(3 / 1.05)
    content["rosbag2_bagfile_information"]["relative_file_paths"] = ["record_0.db3"]
    metadata.write_text(yaml.safe_dump(content))
    assert catalog.list_bags()[0]["message_count"] == 4


def test_split_bag_reads_earliest_image_info_for_each_topic(tmp_path, make_bag):
    folder = tmp_path / "split"
    first = make_bag(folder / "first.db3")
    second = make_bag(folder / "second.db3", start=500_000_000)
    with sqlite3.connect(first) as db:
        db.execute("DELETE FROM messages WHERE topic_id=2")
        db.execute("UPDATE messages SET data=? WHERE topic_id=1", (raw_image(8, 4),))
    with sqlite3.connect(second) as db:
        db.execute("UPDATE messages SET data=? WHERE topic_id=1", (raw_image(17, 9),))
        db.execute("UPDATE messages SET data=? WHERE topic_id=2", (raw_image(23, 11),))
    (folder / "metadata.yaml").write_text(yaml.safe_dump({"rosbag2_bagfile_information": {
        "storage_identifier": "sqlite3", "relative_file_paths": [first.name, second.name],
    }}))
    bag, = BagCatalog(tmp_path).list_bags()
    assert [(topic["width"], topic["height"], topic["encoding"]) for topic in bag["topics"]] == [
        (17, 9, "mono8"), (23, 11, "mono8"),
    ]


def test_empty_and_corrupt_bags_do_not_hide_good_bag(tmp_path, make_bag):
    assert BagCatalog(tmp_path).list_bags() == []
    make_bag(tmp_path / "good.db3")
    (tmp_path / "bad.db3").write_text("not sqlite")
    invalid = tmp_path / "invalid"
    invalid.mkdir()
    (invalid / "metadata.yaml").write_text("[]")
    bags = BagCatalog(tmp_path).list_bags()
    assert len(bags) == 3
    assert sum(bool(bag["error"]) for bag in bags) == 2


@pytest.mark.parametrize("bag_id", ["../outside.db3", "/etc/passwd", "missing.db3", ""])
def test_cannot_resolve_outside_or_unknown_file(tmp_path, bag_id):
    with pytest.raises(CatalogError):
        BagCatalog(tmp_path).resolve(bag_id)


def test_symlink_escape_is_rejected(tmp_path, make_bag):
    outside = make_bag(tmp_path / "outside.db3")
    assets = tmp_path / "assets"
    assets.mkdir()
    (assets / "linked.db3").symlink_to(outside)
    catalog = BagCatalog(assets)
    assert catalog.list_bags()[0]["error"]
    with pytest.raises(CatalogError):
        catalog.resolve("linked.db3")


def test_metadata_escape_is_rejected(tmp_path, make_bag):
    make_bag(tmp_path / "outside.db3")
    folder = tmp_path / "assets" / "bag"
    folder.mkdir(parents=True)
    (folder / "metadata.yaml").write_text(yaml.safe_dump({"rosbag2_bagfile_information": {
        "storage_identifier": "sqlite3", "relative_file_paths": ["../../outside.db3"],
    }}))
    assert BagCatalog(tmp_path / "assets").list_bags()[0]["error"]


def test_cyclic_symlink_does_not_break_catalog(tmp_path, make_bag):
    make_bag(tmp_path / "good.db3")
    (tmp_path / "cyclic.db3").symlink_to("cyclic.db3")
    bags = BagCatalog(tmp_path).list_bags()
    assert len(bags) == 2
    assert bags[0]["error"]
    assert bags[1]["error"] is None
