# udev rule kit for the IR camera (`/dev/video/pir_camera`)

This kit gives the Pattern-C IR camera (HD USB Camera, `32e4:9230`, called `pir_camera` in PX) a
**fixed symlink**, so launch files and code do not depend on the `/dev/videoX` number. The number
changes with boot order, USB port and reconnects.

The same steps work for any USB camera. Only three things change: `idVendor`, `idProduct` and the
symlink name.

| File | Purpose |
|---|---|
| `rules/99-pir_camera.rules` | The udev rule |
| `scripts/setup_udev.sh` | Installs the rule, reloads udev, adds groups and checks the result |
| `scripts/docker_run.sh` | Starts the container with the resolved camera node |
| `scripts/kill_camera_users.sh` | Frees the camera if another process holds it |

## 1. Collect device information

```bash
lsusb                       # read VendorID:ProductID, e.g. "HD USB Camera" -> 32e4:9230
v4l2-ctl --list-devices     # find the /dev/videoX nodes of the camera
```

One UVC camera usually creates **two** `/dev/videoX` nodes: one for video capture and one for UVC
metadata only. The metadata node has no formats and cannot be opened, so the rule must match only
the capture node.

```bash
v4l2-ctl --device=/dev/videoX --list-formats-ext                    # lists MJPG / YUYV -> capture node
udevadm info --attribute-walk --name=/dev/videoX | grep 'ATTR{index}'  # "0" = capture, "1" = metadata
udevadm info --attribute-walk --name=/dev/videoX                    # SUBSYSTEM, idVendor, idProduct, serial
```

## 2. Write the rule

Create `/etc/udev/rules.d/99-<name>.rules`. The number sets the order; higher numbers are applied
later and can override other rules.

```udev
SUBSYSTEM=="video4linux", ATTRS{idVendor}=="32e4", ATTRS{idProduct}=="9230", ATTR{index}=="0", SYMLINK+="video/pir_camera", MODE="0666"
```

| Key | Meaning |
|---|---|
| `SUBSYSTEM=="video4linux"` | V4L2 devices only |
| `ATTRS{idVendor}` / `ATTRS{idProduct}` | The camera model |
| `ATTR{index}=="0"` | **Capture node only** (excludes the metadata node) |
| `SYMLINK+="video/pir_camera"` | Creates `/dev/video/pir_camera` |
| `MODE="0666"` | Read / write for all users |

`ATTR{index}` is required: both nodes have the same vendor, product and serial, so `index` is the
only attribute that tells them apart. Without it, the symlink can point at the metadata node and
opening the camera fails.

**Several cameras of the same model.** Add `ATTRS{serial}=="<serial>"`. Cheap UVC cameras often
share one fixed serial string; in that case, match the USB port instead (for example `KERNELS=="1-4"`).

## 3. Install and reload

```bash
sudo cp rules/99-pir_camera.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=video4linux
```

`scripts/setup_udev.sh` does this, adds the user to the needed groups and checks the result.

## 4. Check

```bash
ls -l /dev/video/pir_camera                                        # -> ../videoX
v4l2-ctl -d "$(readlink -f /dev/video/pir_camera)" --get-fmt-video  # must show a video format
```

## 5. Opening the camera in code

OpenCV `VideoCapture` cannot always guess the backend for a path like `/dev/video/<name>`
(a subfolder and no number). It may fall back to GStreamer or `CAP_IMAGES` and fail. Set the V4L2
backend explicitly:

```cpp
cap_.open(device_path, cv::CAP_V4L2);
```
```python
cap = cv2.VideoCapture("/dev/video/pir_camera", cv2.CAP_V4L2)
```

## 6. Docker

Pass the **resolved node** into the container, and give it the name that the launch file expects.

```bash
DEV=$(readlink -f /dev/video/pir_camera)              # e.g. /dev/video2
docker run ... --device="${DEV}:/dev/video/pir_camera" ...
```

The name on the right of `:` must match `camera_path` in the launch file, or the container
reports `Failed to open camera`.

## Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| No symlink | Wrong VID/PID, rules not reloaded | Check with `udevadm info`, then reload and trigger |
| Symlink exists but the camera does not open | It points at the metadata node | Add `ATTR{index}=="0"` |
| `CAP_IMAGES: can't find starting number` | OpenCV guessed the wrong backend | Use `cv::CAP_V4L2` |
| `Failed to open camera` in Docker | Device name in the container ≠ `camera_path` | Match the right side of `--device` to `camera_path` |
| Permission denied | User is not in the `video` group | `usermod -aG video $USER` and log in again, or `MODE="0666"` |
| Device busy | Another process holds the camera | `scripts/kill_camera_users.sh` |
