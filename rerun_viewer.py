"""Shows the orientation that the ESP32 publishes on MQTT in the Rerun viewer.

    python rerun_viewer.py                  the broker runs on this computer
    python rerun_viewer.py 192.168.1.10     the broker runs somewhere else
"""
import json
import sys

import numpy as np
import paho.mqtt.client as mqtt
import rerun as rr
import rerun.blueprint as rrb

BROKER = sys.argv[1] if len(sys.argv) > 1 else "localhost"
TOPIC = "imu/orientation"

# --- The broker first: without one there is nothing to show ---------------------
client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
try:
    client.connect(BROKER, 1883)
except OSError:
    sys.exit(f"No MQTT broker at {BROKER}:1883. Start one first:  mosquitto -c mosquitto.conf")

# --- The picture: a box that turns like the sensor, and a plot of three angles ----
last_30_s = rrb.VisibleTimeRange("board_time",
                                 start=rrb.TimeRangeBoundary.cursor_relative(seconds=-30),
                                 end=rrb.TimeRangeBoundary.cursor_relative())
camera = rrb.EyeControls3D(position=(-0.75, -0.45, 0.5), look_target=(0, 0, 0.05), eye_up=(0, 0, 1))
layout = rrb.Blueprint(
    rrb.Horizontal(rrb.Spatial3DView(origin="world", name="Orientation", eye_controls=camera),
                   rrb.TimeSeriesView(origin="angles", name="Angles (deg)", time_ranges=last_30_s),
                   column_shares=[3, 2]),
    collapse_panels=True)

rr.init("imu_orientation_ekf")
rr.spawn(memory_limit="1GiB", default_blueprint=layout)
rr.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
rr.log("world/room", rr.Arrows3D(origins=[[0, 0, 0]] * 3, vectors=np.eye(3) * 0.45, radii=0.002,
                                 colors=[(150, 150, 150)] * 3, labels=["north", "west", "up"]), static=True)
rr.log("world/imu/board", rr.Boxes3D(half_sizes=[(0.15, 0.10, 0.02)], colors=[(255, 160, 40)], labels=["IMU"]), static=True)
rr.log("world/imu", rr.TransformAxes3D(0.30), static=True)   # the sensor's axes: x red, y green, z blue
rr.log("angles", rr.SeriesLines(names=["roll", "pitch", "yaw"]), static=True)

# --- The data: every MQTT message moves the box --------------------------------
offset, last_t = 0.0, 0.0


def on_message(client, userdata, message):
    global offset, last_t
    data = json.loads(message.payload)
    R = np.array(data["R"]).reshape(3, 3)
    if data["t"] < last_t:          # the board was restarted: its clock began at 0 again
        offset += last_t
    last_t = data["t"]

    # R = Rz(yaw) Ry(pitch) Rx(roll); yaw 0 = the sensor's X axis points north, +90 = west
    roll = np.degrees(np.arctan2(R[2, 1], R[2, 2]))
    pitch = np.degrees(-np.arcsin(np.clip(R[2, 0], -1, 1)))
    yaw = np.degrees(np.arctan2(R[1, 0], R[0, 0]))

    rr.set_time("board_time", duration=offset + data["t"])
    rr.log("world/imu", rr.Transform3D(mat3x3=R))
    rr.log("angles", rr.Scalars([roll, pitch, yaw]))


client.on_connect = lambda client, userdata, flags, reason, properties: client.subscribe(TOPIC)
client.on_message = on_message
print(f"Listening to {TOPIC} on {BROKER}. Stop with Ctrl+C.")
try:
    client.loop_forever()
except KeyboardInterrupt:
    pass
