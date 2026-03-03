# NVIDIA Jetson + MIPI-CSI (IMX219) Quick Start Guide

This guide covers building and running the `v4l2_camera` ROS 2 node with **CUDA-accelerated Bayer (RG10) debayering** on NVIDIA Jetson platforms (Orin Nano, Xavier NX, etc.) with MIPI-CSI cameras like the IMX219.

---

## Prerequisites

| Requirement | Minimum |
|---|---|
| NVIDIA Jetson (JetPack) | JetPack 5.x+ (L4T 35+) |
| ROS 2 | Galactic / Humble / Rolling |
| CUDA Toolkit | Included with JetPack |
| Camera | MIPI-CSI (e.g. IMX219, Raspberry Pi Camera Module V2) |

Ensure ROS 2 is sourced:
```bash
source /opt/ros/<distro>/setup.bash
```

---

## 1. Verify Camera Hardware

```bash
# List all video devices
v4l2-ctl --list-devices

# Check supported formats (replace video0 if needed)
v4l2-ctl --device=/dev/video0 --list-formats-ext
```

Expected output for IMX219:
```
[0]: 'RG10' (10-bit Bayer RGRG/GBGB)
        Size: Discrete 3280x2464   @ 21 fps
        Size: Discrete 3280x1848   @ 28 fps
        Size: Discrete 1920x1080   @ 30 fps
        Size: Discrete 1640x1232   @ 30 fps
        Size: Discrete 1280x720    @ 60 fps
```

---

## 2. Build

```bash
cd ~/ros2_ws  # or wherever your workspace is

# Clone (if not already done)
git clone https://github.com/PhotonFlow/V4L2_with_RG10.git src/V4L2_with_RG10

# Build with CUDA support
colcon build --packages-select v4l2_camera --cmake-args -DCMAKE_BUILD_TYPE=Release
```

You should see in the build log:
```
-- CUDA Support is enabled in v4l2_camera
```

> **Duplicate package error?** If you see `Duplicate package names not supported: v4l2_camera`, you have two copies of this package in your workspace. Remove one and rebuild.

---

## 3. Run

```bash
source install/setup.bash

ros2 run v4l2_camera v4l2_camera_node --ros-args \
  -p video_device:="/dev/video0" \
  -p pixel_format:="RG10" \
  -p output_encoding:="rgb8" \
  -p bayer_pattern:="rggb" \
  -p image_size:="[1920,1080]" \
  -p use_sensor_data_qos:=true
```

### Parameters

| Parameter | Default | Description |
|---|---|---|
| `video_device` | `/dev/video0` | V4L2 device path |
| `pixel_format` | `YUYV` | Camera FOURCC code. Use `RG10` for 10-bit Bayer MIPI-CSI cameras |
| `output_encoding` | `rgb8` | Output encoding. `rgb8` triggers GPU debayering for Bayer inputs |
| `bayer_pattern` | `rggb` | CFA pattern: `rggb`, `bggr`, `gbrg`, or `grbg` |
| `image_size` | `[640,480]` | `[width, height]` — must match a supported resolution |
| `use_sensor_data_qos` | `false` | Use `BEST_EFFORT` QoS (lower latency, recommended for cameras) |
| `use_v4l2_buffer_timestamps` | `true` | Use hardware timestamps from V4L2 buffers |

---

## 4. Verify

In a separate terminal:

```bash
source install/setup.bash

# Check frame rate
ros2 topic hz /image_raw

# Check encoding
ros2 topic echo /image_raw --field encoding --once
# Expected: rgb8
```

---

## 5. Adjust Exposure & Gain

IMX219 on Tegra requires `override_enable` for runtime control changes:

```bash
# Enable runtime control override
v4l2-ctl -d /dev/video0 -c override_enable=1

# Atomic update using group_hold
v4l2-ctl -d /dev/video0 -c group_hold=1
v4l2-ctl -d /dev/video0 -c gain=171         # range: 16–171
v4l2-ctl -d /dev/video0 -c exposure=200000   # range: 13–683710 (µs)
v4l2-ctl -d /dev/video0 -c group_hold=0
```

List all available controls:
```bash
v4l2-ctl -d /dev/video0 -l
```

Read back current values:
```bash
v4l2-ctl -d /dev/video0 -C exposure,gain
```

> **Note:** Higher exposure values reduce frame rate. At `exposure=683710` you get ~1.5 fps.

---

## 6. Save a Frame (Headless / SSH)

When running headless (no display), capture a frame to disk:

```bash
python3 -c "
import rclpy, cv2
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

rclpy.init()
node = Node('snap')
br = CvBridge()
done = False
qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)

def cb(msg):
    global done
    if done:
        return
    done = True
    img = br.imgmsg_to_cv2(msg, 'bgr8')
    cv2.imwrite('/home/nvidia/snap.jpg', img)
    print('Saved /home/nvidia/snap.jpg', img.shape)

node.create_subscription(Image, '/image_raw', cb, qos)

while rclpy.ok() and not done:
    rclpy.spin_once(node, timeout_sec=1.0)
    if not done:
        print('Waiting for frame...')

node.destroy_node()
rclpy.shutdown()
"
```

> **QoS must match the publisher.** If camera was started with `use_sensor_data_qos:=true`, use `BEST_EFFORT` in subscribers. If `false` (default), use `RELIABLE` (QoS depth `10`).

---

## 7. Bayer Pattern Tuning

If colors look wrong (green/magenta tint, wrong color channels), the Bayer pattern may not match. Restart the camera node with each pattern until colors are correct:

```bash
-p bayer_pattern:="rggb"    # IMX219 default (RGRG/GBGB)
-p bayer_pattern:="bggr"
-p bayer_pattern:="gbrg"
-p bayer_pattern:="grbg"
```

The correct pattern produces natural-looking whites and skin tones with no dominant color cast.

---

## Supported Pixel Formats

| Camera Format | FOURCC | Pipeline | GPU Accelerated |
|---|---|---|---|
| 10-bit Bayer RGGB | `RG10` | Bayer → RGB8 (CUDA/NPPI) | Yes |
| YUYV 4:2:2 | `YUYV` | YUV → RGB8 (CUDA/NPPI) | Yes |
| UYVY 4:2:2 | `UYVY` | YUV → RGB8 (CUDA/NPPI) | Yes |
| Grayscale 8-bit | `GREY` | Mono passthrough | N/A |
| 8-bit Bayer (all patterns) | `RGGB`/`BA81`/`GBRG`/`GRBG` | CPU `cv_bridge` | No |

---

## Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| All white image | Bit-depth shift overflow | Ensure code uses `nppiRShiftC_16u_C1IR(8, ...)` before CFA |
| Very dark image | Low exposure/gain defaults | Set `override_enable=1`, increase `exposure` and `gain` via `v4l2-ctl` |
| Green/teal tint | Wrong Bayer pattern | Try all 4 `bayer_pattern` values |
| `GTK backend` crash | No display (headless SSH) | Use the Python snap script above, or `ssh -X` with an X server |
| Subscriber hangs | QoS mismatch | Match publisher QoS: `BEST_EFFORT` if `use_sensor_data_qos:=true` |
| `nppiConvert_16u8u_C3R` not found | Missing NPP library | Ensure `${CUDA_nppidei_LIBRARY}` is in `target_link_libraries` |
| Duplicate package error | Two copies in workspace | Remove one `ros2_v4l2_camera` directory |
| Exposure changes ignored | Tegra CSI requires override | `v4l2-ctl -c override_enable=1` before setting exposure/gain |

---

## Architecture (CUDA Bayer Pipeline)

```
V4L2 capture (RG10, 16-bit Bayer)
        │
        ▼
cudaMemcpy2D  →  GPU (1-ch 16U, NPPI-aligned)
        │
        ▼
nppiRShiftC_16u_C1IR(8)   — normalize left-aligned 10-bit → [0,255]
        │
        ▼
nppiCFAToRGB_16u_C1C3R    — Malvar-He-Cutler 5×5 demosaic
        │
        ▼
nppiConvert_16u8u_C3R      — 16U → 8U (saturating cast)
        │
        ▼
cudaMemcpy2D  →  CPU (sensor_msgs/Image, rgb8)
        │
        ▼
ROS 2 publish on /image_raw
```
