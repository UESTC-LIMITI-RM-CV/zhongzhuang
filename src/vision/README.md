# vision

OpenCV viewer for the armor detector's external ROS topic interfaces.

It displays:

- the compressed detector preview (`/detector/result_img/compressed`)
- the four key points from every `Armor` in `/detector/armors`
- message fields actually transmitted by `/detector/armors`
- `/camera_info`, `/task_mode`, and `/detector/marker` status

The detector renders and JPEG-encodes preview images in a background thread. The
viewer therefore does not block camera capture, model inference, or
`/detector/armors_raw`. When rendering falls behind, only old preview frames are
dropped. The debug image defaults to 720x540 and follows the detector frame rate.

Run:

```bash
ros2 run vision armor_debug_view
```

Optional topic remaps:

```bash
ros2 run vision armor_debug_view --ros-args \
  -p image_topic:=/detector/image_roi \
  -p compressed_image_topic:=/detector/result_img/compressed \
  -p use_compressed_image:=true \
  -p armors_topic:=/detector/armors \
  -p camera_info_topic:=/camera_info \
  -p task_mode_topic:=/task_mode \
  -p marker_topic:=/detector/marker
```

To display the uncompressed `/detector/result_img` topic instead, set
`use_compressed_image:=false`.

Press `q` in the window to quit.

One-shot camera + detector + viewer launch:

```bash
ros2 launch vision armor_debug_stack.launch.py
```

Useful overrides:

```bash
ros2 launch vision armor_debug_stack.launch.py \
  use_hik_camera:=true \
  image_topic:=/image_raw \
  binary_thres:=120 \
  use_classifier:=true \
  classifier_filter:=false
```
