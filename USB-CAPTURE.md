# Xbox 360 Kinect stream measurements

This camera reported USB ID `045e:02ae`, firmware `5.1.0004`, chip `00202020` and FPGA `010b`. Its single USB configuration exposed one camera interface with two isochronous inputs, `0x81` and `0x82`. The two requested layouts, RGB with raw IR and RGB with depth and raw IR, both require simultaneous RGB and raw IR. Neither layout was available on the measured routes.

## What reached the Mac

The [routing capture](captures/routing.txt) counts nonempty USB packets before the viewer checks the packet type or expected image length. The diagnostic used the same libusb transport as the viewer with an observer at the start of the isochronous completion callback. No image data was saved. The selector values below are read back from the device after configuration. The combined RGB and IR requests were made in both startup orders.

| Selector 0x05 | Selector 0x06 | 0x81 payload | 0x82 payload |
| --- | --- | --- | --- |
| 1 (color) | 2 (depth) | 307,200 bytes of Bayer color | 422,400 bytes of depth |
| 3 (IR) | 2 (depth) | 390,400 bytes of raw IR | 422,400 bytes of depth |
| 1 (color) | 3 (IR) | 307,200 bytes of Bayer color | 422,400 bytes of depth |
| 3 (IR) | 1 (color) | 390,400 bytes of raw IR | 422,400 bytes of depth |

Each interval ran for approximately 1.5 seconds after warmup. Each endpoint delivered 44 or 45 framed payloads within the observation window. All measured routes showed only image packet flags `81/82/85` on endpoint `0x81` and depth flags `71/72/75` on `0x82`. There were no failed transfers or invalid headers in those intervals. The raw IR and depth capture included matching camera clock ticks on both endpoints.

## How we distinguished depth from intensity

The [packing capture](captures/packing.txt) repeated the color plus depth and color plus IR selections using two depth packing settings. In both selections, changing depth packing from 11 to 10 bits changed the second channel's payload from 422,400 to 384,000 bytes. Both sizes represent 640 × 480 depth samples. The fraction of maximum-valued samples, the missing-depth code, stayed near 64–65% across both settings in this scene. The raw IR reference on `0x81` was 640 × 488 × 10 bits, or 390,400 bytes, with fewer than 0.01% maximum-valued samples. The evidence supports a depth output even when the second selector reads back as IR.

The browser receives decoded pixels. One three-second observation of the IR + depth view delivered 91 distinct IR intensity frames and 91 distinct depth previews. Color + depth ran at about 30 fps per panel in a separate observation. Neither observation establishes simultaneous color and IR.

## Lower resolution at 30 fps

The [320 × 240 capture log](captures/qvga.txt) records both color and infrared selector assignments in both startup orders. The device accepted [the QVGA preset](https://github.com/avin2/SensorKinect/blob/unstable/Source/XnDeviceSensorV2/XnHostProtocol.cpp#L178-L229) for all three resolution registers. Each attempt failed on the first stream start with [status 5, invalid parameters](https://github.com/avin2/SensorKinect/blob/unstable/Source/XnDeviceSensorV2/XnHostProtocol.h#L130-L144). No QVGA frames arrived. The inspector restored all three resolution registers to VGA and verified the readback. This result leaves the bandwidth question open because the device rejected the preset before streaming.

## Interpretation and limits

The [legacy PrimeSense definitions](https://github.com/avin2/SensorKinect/blob/unstable/Include/XnIOParams.h#L166-L177) list a tentative color plus IR mode. This Kinect accepted those selector values, but the outgoing streams retained the image and depth roles. The [SensorKinect stream manager](https://github.com/avin2/SensorKinect/blob/unstable/Source/XnDeviceSensorV2/XnFirmwareStreams.cpp#L121-L171) also treats RGB and infrared as mutually exclusive. Section 2.1 of [Kinect Unleashed](https://www.mva-org.jp/Proceedings/2013USB/papers/09-14.pdf#page=2) describes these image and disparity channels.

The measurements apply to the connected unit, its installed firmware and the examined configurations. They do not establish the behavior of different firmware or a modified device. The viewer does not alternate exposures, repeat a held frame or label a depth preview as raw IR.

## Reproduce the measurements on macOS

The optional [route inspector](tools/route_trace.c) uses the same USB transfer code as the viewer. Build it with the viewer prerequisites in the [readme](README.md). Stop the viewer before running a capture because the tool needs exclusive access to the Kinect. It briefly reconfigures the two camera endpoints. It prints aggregate transport and pixel statistics without storing camera images.

```sh
python3 build_driver.py --tools
.driver/route_trace routing
.driver/route_trace packing
.driver/route_trace qvga
```

The routing command observes six channel selections for about 1.5 seconds each. The packing command observes five selections for about 1.1 seconds each. Each capture also allows time for stream setup. The selection lines show register writes in order. The readback lines show what the device acknowledged. Endpoint counts and sizes show what it actually sent.

The optional `qvga` command tries four starts at 30 fps, restores VGA and exits with a nonzero status if any start failed. Check the final readback for `color=1 infrared=1 depth=1`.
