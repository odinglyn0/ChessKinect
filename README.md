# ChessKinect

Open [the viewer](http://127.0.0.1:8765/) to see the Xbox 360 Kinect's RGB and depth feeds side by side. They run concurrently at 640 × 480 with a target of 30 fps each. The two panels show separate frames with no compositing or synthetic stereo. The depth view maps the infrared sensor's disparity readings to grayscale. Brighter means nearer, and black means no reading. Contrast adapts to the scene.

| Control | View |
| --- | --- |
| **D** or **C** | Both live feeds, RGB on the left and IR-derived depth on the right |
| **I** | Raw infrared intensity on the left and depth from the same sensor on the right, both live |
| **V** or the slider | Switch between single-camera views |
| **1** or **2** | RGB only or raw IR only |

The selector also lists **RGB + IR** and **RGB + Depth + IR**. Both controls are disabled with this driver. On the measured Xbox 360 Kinect, switching to raw IR replaces the color feed. The viewer hides a stalled image and its frame rate after 500 ms without a fresh frame. Each panel resumes independently.

The Kinect v1 has one color imager and one infrared imager. RGB and raw IR intensity share USB endpoint `0x81`. The independent endpoint `0x82` carries processed depth. The viewer changes video mode on demand and keeps it running until the next selection. A hardware mode change takes time. The viewer only displays concurrent streams side by side. [Measurements on this Kinect](USB-CAPTURE.md) show how the channel selection limits RGB and raw IR capture.

The visible range (approximately 380–780 nm) and infrared emitter wavelength (approximately 830 nm) are references. The device does not measure wavelength.

## Run on macOS

Install the Xcode command-line tools, Homebrew, Node.js and Python 3.9 or later. Connect the Kinect's power adapter and USB cable, then run the following in this directory.

```sh
brew install libusb
npm ci
npm run build
python3 build_driver.py
python3 server.py
```

The service listens on loopback only. Stop it with **Ctrl+C**. If the device disconnects, the viewer reconnects automatically. Only one process can own the camera interface at a time.

## Capture library

The project includes a user-space driver for the Xbox 360 Kinect camera (`045e:02ae`). It uses libusb for transport. The driver configures the streams, queues isochronous transfers, reassembles frames on completion and decodes Bayer RGB, packed 10-bit infrared and 11-bit depth. USB control requests and acknowledgments occur during setup, reconfiguration and shutdown. During capture, the driver blocks on transfer events.

Open `kinect.UsbCamera` as a context manager. Call `configure("rgb", True)` for RGB and depth, `configure("ir", True)` for IR and depth, `configure("rgb", False)` for color only, or `configure("ir", False)` for infrared only. Each blocking `receive()` returns `(mode, width, height, pixels, received_ns)` for the next completed frame. The timestamp comes from the host monotonic clock when the last USB packet is processed. Use each handle from one thread.

## Local stream

`GET /api/views` returns the ordered feeds and availability reason for each layout. A null reason means the driver supports that layout. The viewer reads this list once on startup. The available views are `dual`, `ir-depth`, `rgb` and `ir`. Requests for `rgb-ir` or `rgb-depth-ir` return HTTP 422 with the reason and leave the active capture running.

One same-origin `POST /api/stream-v2?view={view}` selects the view and streams the response continuously. A read-only client can subscribe to the active view with `GET /api/stream-v2?view={view}`. The server retains only the latest frame per feed so a slow viewer skips superseded frames. Changing view in another tab ends the old subscription.

The `application/octet-stream` body contains consecutive records. Each record starts with a 16-byte little-endian header (`<B3xIQ`) containing a one-byte kind, three reserved bytes, a four-byte payload length and an eight-byte host receipt timestamp in nanoseconds. Read exactly the declared number of bytes after each header. Transport chunk boundaries need not match records.

| Kind | Payload |
| --- | --- |
| 0 | UTF-8 device status |
| 1 | RGB24, 640 × 480 |
| 2 | Grayscale depth preview, 640 × 480 |
| 3 | Infrared intensity, 640 × 488, 8 bits per pixel |
| 4 | View changed, empty payload |

[Stream configuration](https://github.com/OpenKinect/libfreenect/blob/v0.7.5/src/cameras.c#L860-L1052) · [Visible spectrum](https://www.icnirp.org/en/frequencies/visible/index.html) · [Kinect v1 emitter and sensor description](https://www.mdpi.com/1424-8220/19/5/1072)
