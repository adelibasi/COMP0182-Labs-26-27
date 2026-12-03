"""Read the fixed Gazebo arena and check the local simulator master."""

from __future__ import annotations

import os
import socket
import xml.etree.ElementTree as ET
from urllib.parse import urlsplit

NAMES = {"A": "tb_lab8_a", "B": "tb_lab8_b"}


def check_master_available(uri=None):
    """Refuse another simulator's master; never stop an existing process."""
    uri = uri or os.environ.get("GAZEBO_MASTER_URI", "http://localhost:11345")
    master = urlsplit(uri)
    if master.scheme != "http" or master.hostname not in {
        "localhost",
        "127.0.0.1",
        "::1",
    }:
        raise ValueError("Lab 8 requires a local HTTP Gazebo master")
    try:
        connection = socket.create_connection(
            (master.hostname, master.port or 11345), timeout=0.2
        )
    except ConnectionRefusedError:
        return
    except OSError as error:
        raise RuntimeError(
            "Cannot check the configured Gazebo master"
        ) from error
    connection.close()
    raise RuntimeError("Gazebo master is occupied; close the old simulator")


def read_arena(world_file):
    """Read the arena frame and wall collision boxes from the Gazebo world."""
    model = ET.parse(world_file).find("world/model[@name='map_walls']")
    tx, ty, _, roll, pitch, yaw = map(float, model.findtext("pose").split())
    if roll or pitch:
        raise ValueError("Expected a level arena")

    walls = []
    for link in model.findall("link"):
        x, y, _, roll, pitch, angle = map(float, link.findtext("pose").split())
        if roll or pitch or angle:
            raise ValueError("Expected axis-aligned walls in the arena frame")
        size = link.findtext("collision/geometry/box/size")
        width, depth, _ = map(float, size.split())
        walls.append(
            (x - width / 2, y - depth / 2, x + width / 2, y + depth / 2)
        )
    return (tx, ty, yaw), walls
