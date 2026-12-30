"""Encode native gz-gui screenshots, using their timestamps to handle frame drops."""
from pathlib import Path
import sys,tempfile,subprocess,struct
import numpy as np
d=Path(sys.argv[1])
paths=sorted((d/'frames').glob('*.png'),key=lambda p:p.stat().st_mtime_ns)
assert len(paths)>10
times=np.array([p.stat().st_mtime_ns for p in paths],dtype=np.int64)
times=(times-times[0])*1e-9
w,h=struct.unpack('>II',paths[0].read_bytes()[16:24])
print(len(paths),w,h,times[-1],np.diff(times).max())
with tempfile.TemporaryDirectory() as links:
    for i,t in enumerate(np.arange(0,times[-1]+.05,.1)):
        p=paths[int(np.argmin(abs(times-t)))]
        (Path(links)/f'{i:04}.png').symlink_to(p.resolve())
    subprocess.run(['gst-launch-1.0','-qe','multifilesrc','location='+links+'/%04d.png',
       'caps=image/png,framerate=10/1','!','pngdec','!','videoconvert','!','videobox',
       f'right={-(w%2)}',f'bottom={-(h%2)}','!','videoconvert','!',
       'video/x-raw,format=I420,pixel-aspect-ratio=1/1','!','x264enc','pass=qual',
       'quantizer=17','speed-preset=fast','threads=2','!','h264parse','!','mp4mux',
       'faststart=true','!','filesink','location='+str(d/'gazebo.mp4')],check=True,timeout=35)
