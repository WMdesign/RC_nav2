from pathlib import Path
import xml.etree.ElementTree as ET

p = Path(__file__).resolve().parents[1]
w = ET.parse(p / "worlds/ROBOCON2027.world")
assert len(w.findall(".//collision")) == len(w.findall(".//visual")) == 760
for uri in set(x.text for x in w.findall(".//uri")):
    f = p / ("models/" + uri[8:] + "/model.sdf" if uri.startswith("model://") else "worlds/" + uri)
    print(uri, f.stat().st_size)
r = p / "robots/reference_robot"
for m in ET.parse(r / "robot.urdf").findall(".//mesh"):
    assert (r / m.get("filename")).is_file()
assert (
    ET.parse(p / "robots/diff_robot/fishbot_gazebo.urdf").find('.//plugin[@name="diff_drive"]')
    is not None
)
