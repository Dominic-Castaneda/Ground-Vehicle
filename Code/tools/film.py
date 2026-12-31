#!/usr/bin/env python3
"""Films a run with one camera that follows the vehicle.
    python film.py camera > film.sdf        then launch with film:=$PWD/film.sdf
    python film.py save PICTURES            saves every frame, named by simulation time, until Ctrl+C
Join the frames at 30 a second (ffmpeg) for a video at normal speed, however slowly the computer drew them."""
import os
import sys
import time

if sys.argv[1] == 'camera':
    print('''<plugin filename="gz-sim-python-system-loader-system" name="gz::sim::systems::PythonSystemLoader"><module_name>film_camera</module_name></plugin>
<model name="film_camera"><static>true</static><pose>1 2 2.5 0 .7 1.57</pose><link name="link"><sensor name="cam" type="camera"><topic>film/follow</topic>
<update_rate>30</update_rate><always_on>1</always_on><camera><horizontal_fov>1.0123</horizontal_fov><image><width>1920</width><height>1080</height>
<anti_aliasing>8</anti_aliasing></image><clip><near>.05</near><far>60</far></clip></camera></sensor></link></model>''')
else:
    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node
    from PIL import Image as Picture
    out = sys.argv[2]
    os.makedirs(out, exist_ok=True)

    def save(m):
        t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
        Picture.frombytes('RGB', (m.width, m.height), m.data).save(f'{out}/{t:08.3f}.jpg', quality=95)
    node = Node()
    node.subscribe(Image, '/film/follow', save)
    while True:
        time.sleep(1)
