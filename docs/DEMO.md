# Recording a Nav2 mission

This procedure records the Gazebo and RViz navigation demo. The [README replay](../README.md) comes from a separate MuJoCo arm simulation.

## Run the demo

Install FFmpeg and [build the ROS 2 workspace](../README.md). Source the workspace in every terminal. Launch Gazebo and RViz in the first terminal.

```bash
sudo apt install -y ffmpeg
source ~/ros2_ws/install/setup.bash
ros2 launch warehouse_amr_description bringup_sim.launch.py
```

Monitor the state transitions and final reports in separate terminals before starting a mission.

```bash
ros2 topic echo /mission/state
```

```bash
ros2 topic echo /mission/report
```

Once Nav2 is active, launch the three demo missions and append their results to a JSONL file.

```bash
ros2 launch warehouse_amr_mission mission.launch.py \
    metrics_path:=/tmp/amr_missions.jsonl
```

## Capture and export

A 20-second excerpt can include the RViz map and global path (0–3 s), aisle traversal (3–12 s), state transitions (12–17 s) and a final report with outcome and elapsed time (17–20 s). These are editing intervals. A mission can take longer.

From the repository root, adjust the X11 screen, capture area and offset to match the display. The example records 28 seconds to allow an 8-second trim.

```bash
ffmpeg -f x11grab -framerate 30 -video_size 1920x1080 -i :0.0+0,0 \
       -t 28 -c:v libx264 -preset ultrafast -crf 23 /tmp/demo.mp4

ffmpeg -ss 8 -i /tmp/demo.mp4 -t 20 \
       -vf "fps=12,scale=960:-1:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse" \
       docs/media/demo.gif

ls -lh docs/media/demo.gif
```

For a clip larger than 8 MB, try 10 fps or a width of 800 px. On Wayland use `wf-recorder`. On macOS, `screencapture -V 20 -x /tmp/demo.mov` captures a 20-second clip. Adjust the input path and omit the trim for that clip.

After generating and reviewing `docs/media/demo.gif`, a reference from the root README can use the relative path `docs/media/demo.gif`. For an optional GitHub social preview, export a 1280 × 640 PNG of the RViz view and select **Settings → General → Social preview**.
