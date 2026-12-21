# Kinect Camera Viewer

Preview the two physical imagers in an Xbox 360 Kinect on macOS. Camera 1 is RGB (640 × 480), and camera 2 is grayscale infrared (640 × 488). Drag the two-position slider or press **V** to switch, or press **1** or **2** to select a camera directly.

The Kinect v1 supplies RGB and IR through mutually exclusive video modes. It has one imager for each band and uses structured light for depth. It cannot provide a simultaneous stereo pair in either band. The IR wavelength label is the projector's nominal wavelength (approximately 830 nm). The camera reports image intensity and has no wavelength readout. The RGB label shows the approximate visible spectrum (380–780 nm) as a reference.

```sh
brew install libfreenect
npm ci
npm run build
python3 build_driver.py
python3 server.py
```

The driver build uses the Xcode command-line tools and Homebrew libusb. It builds a project-local libfreenect 0.7.5 with slower USB reply polling, which prevents camera setup from stalling on the tested Mac. The Homebrew installation stays available as the fallback when the local build is absent.

Open <http://127.0.0.1:8765>. The server only listens on loopback. `Ctrl+C` stops the server. If the camera is unavailable, check the Kinect power adapter and USB data connection. The viewer reconnects automatically.

[Visible spectrum](https://www.icnirp.org/en/frequencies/visible/index.html) · [OpenKinect libfreenect](https://github.com/OpenKinect/libfreenect) · [Kinect v1 emitter and sensor description](https://www.mdpi.com/1424-8220/19/5/1072)
