"""Generate the occupancy map and matching upstream launch configuration."""
from pathlib import Path
import sys

from PIL import Image, ImageDraw
from ament_index_python.packages import get_package_share_directory
import yaml

ROOT = Path(__file__).resolve().parents[1]


def make_map(track, path):
    if track == "straight":
        pose = [0, 0.35, -0.1]
        walls = [(-1, 1, 10, 1), (-1, -1, 10, -1),
                 (-1, -1, -1, 1), (10, -1, 10, 1)]
    else:
        bundled_tracks = {
            "l": "l_corridor.track",
            "square": "square.track",
            "full": "full_test.track",
            "narrow": "narrow_hallway.track",
        }
        filename = bundled_tracks.get(track)
        source = ROOT / "sim/tracks" / filename if filename else Path(track)
        lines = [line.partition("#")[0].split() for line in source.read_text().splitlines()]
        geometry = [list(map(float, line)) for line in lines if line]
        pose, walls = geometry[0][:3], geometry[1:]
    resolution = 0.02
    left = min(min(w[0], w[2]) for w in walls) - 0.5
    bottom = min(min(w[1], w[3]) for w in walls) - 0.5
    width = round((max(max(w[0], w[2]) for w in walls) + 0.5 - left) / resolution)
    height = round((max(max(w[1], w[3]) for w in walls) + 0.5 - bottom) / resolution)
    bitmap = Image.new("L", (width, height), 255)
    draw = ImageDraw.Draw(bitmap)
    draw.rectangle((0, 0, width - 1, height - 1), outline=0)
    for x1, y1, x2, y2 in walls:
        draw.line(((round((x1 - left) / resolution), height - 1 - round((y1 - bottom) / resolution)),
                   (round((x2 - left) / resolution), height - 1 - round((y2 - bottom) / resolution))), fill=0)
    bitmap.save(path.with_suffix(".png"))
    path.with_suffix(".yaml").write_text(f"image: hallway.png\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nresolution: {resolution}\norigin: [{left}, {bottom}, 0]\n")
    return pose



if __name__ == "__main__":
    path = Path("/tmp/hallway/hallway")
    x, y, yaw = make_map(sys.argv[1], path)
    config = Path(get_package_share_directory("f1tenth_gym_ros")) / "config/sim.yaml"
    data = yaml.safe_load(config.read_text())
    data["bridge"]["ros__parameters"].update(
        map_path=str(path), sx=x, sy=y, stheta=yaw,
        scan_distance_to_base_link=0.0, kb_teleop=False,
    )
    config.write_text(yaml.safe_dump(data))
