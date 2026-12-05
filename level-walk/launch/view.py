"""Open the Fortress window, position its camera, then start physics."""
import os
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path


def make_config(output):
    template = Path("/usr/share/ignition/ignition-gazebo6/gui/gui.config")
    xml = template.read_text().split("?>", 1)[-1]
    root = ET.fromstring("<configuration>" + xml + "</configuration>")
    root.find("dialog").set("show_again", "false")
    window = root.find("window")
    window.find("width").text = "1080"
    window.find("height").text = "800"
    window.find("dialog_on_exit").text = "false"
    for panel in root.findall("plugin"):
        if panel.get("filename") in {"ComponentInspector", "EntityTree", "Shapes", "Lights",
                                      "TransformControl", "CopyPaste", "Screenshot"}:
            root.remove(panel)
        elif panel.get("filename") == "MinimalScene":
            panel.find("engine").text = "ogre2"
            panel.find("camera_pose").text = "1.85 -0.86 1.30 0 0.12 2.70"
    output.write_text("\n".join(ET.tostring(child, encoding="unicode") for child in root))


def request(service, kind, payload):
    try:
        result = subprocess.run(["ign", "service", "-s", service, "--reqtype", "ignition.msgs." + kind,
                                 "--reptype", "ignition.msgs.Boolean", "--timeout", "800",
                                 "--req", payload], capture_output=True, text=True, timeout=4)
        return "data: true" in result.stdout
    except subprocess.TimeoutExpired:
        return False


def main():
    trial = Path(sys.argv[1])
    config = trial / "gui.config"
    make_config(config)
    if os.environ.get("LLE_WALK_DESKTOP") == "1":
        (Path(os.environ["XDG_RUNTIME_DIR"]) / "lle-wearer-current-trial").write_text(str(trial) + "\n")
    with (trial / "gui.log").open("w") as log:
        client = subprocess.Popen(["ign", "gazebo", "-g", "--render-engine-gui", "ogre2",
                                   "--gui-config", str(config)], stdout=log, stderr=subprocess.STDOUT,
                                  env={**os.environ, "LIBGL_ALWAYS_SOFTWARE": "1"})
        signal.signal(signal.SIGTERM, lambda *_: client.terminate() if client.poll() is None else None)
        try:
            for _ in range(40):
                if client.poll() is not None:
                    return client.returncode
                if request("/gui/follow", "StringMsg", 'data: "wearer_exo::base_link::shirt_waist"'):
                    request("/gui/follow/offset", "Vector3d", "x: 1.85, y: -0.86, z: 0.24")
                    break
            windows = subprocess.run(["wmctrl", "-lp"], capture_output=True, text=True, check=False)
            for row in windows.stdout.splitlines():
                fields = row.split(maxsplit=4)
                if len(fields) == 5 and fields[2] == str(client.pid):
                    subprocess.run(["wmctrl", "-ir", fields[0], "-T", "2026lle - Human level walking"])
                    subprocess.run(["wmctrl", "-ia", fields[0]])
                    break
            if os.environ.get("LLE_WALK_START_PAUSED") == "1":
                return client.wait()
            for _ in range(20):
                if request("/world/level_walk/control", "WorldControl", "pause: false"):
                    break
                if client.poll() is not None:
                    return client.returncode
                time.sleep(.15)
            else:
                raise RuntimeError("Gazebo world did not accept the play command")
            return client.wait()
        finally:
            if client.poll() is None:
                client.terminate()
                client.wait(timeout=15)


if __name__ == "__main__":
    sys.exit(main())
