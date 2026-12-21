import sqlite3

import pytest


@pytest.fixture
def make_bag():
    def create(path, start=1_000_000_000):
        path.parent.mkdir(parents=True, exist_ok=True)
        with sqlite3.connect(path) as connection:
            connection.executescript("""
                CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT);
                CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB);
            """)
            connection.executemany("INSERT INTO topics VALUES (?, ?, ?, ?)", [
                (1, "/camera1/image", "sensor_msgs/msg/Image", "cdr"),
                (2, "/camera2/image", "sensor_msgs/msg/Image", "cdr"),
                (3, "/ground_truth/pose", "geometry_msgs/msg/PoseStamped", "cdr"),
            ])
            connection.executemany("INSERT INTO messages VALUES (?, ?, ?, ?)", [
                (1, 1, start, b"fixture"),
                (2, 1, start + 50_000_000, b"fixture"),
                (3, 2, start, b"fixture"),
                (4, 3, start + 50_000_000, b"fixture"),
            ])
        return path
    return create
