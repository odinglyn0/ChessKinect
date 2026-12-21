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

The [crop capture](captures/regions.txt) used different [crop settings](https://github.com/avin2/SensorKinect/blob/unstable/Source/XnDeviceSensorV2/XnParams.h#L64-L83) for depth (320 × 240) and IR (384 × 288) after starting the streams. The camera acknowledged the crop settings. Even the ordinary depth and IR reference captures continued to produce full-size payloads. Consequently crop size could not distinguish the source.

The [decimation capture](captures/decimate.txt) kept the image sensors at VGA and used [the driver's 30 fps QVGA depth setting](https://github.com/avin2/SensorKinect/blob/unstable/Source/XnDeviceSensorV2/XnSensorDepthStream.cpp#L278-L282). With decimation enabled, the depth resolution read back as 1 (VGA). Both the depth and IR requests on the second channel still produced 422,400-byte frames at 11 bits per sample.

In the 16-bit packet sample, every observed little-endian word from a recognized depth packet had bits 11 through 15 clear. The bitwise union was `0x07ff` over 5,681,696 words for depth and 5,707,102 words when requesting IR. The missing depth code, 2047, occupied 84.08% and 91.72% of the samples respectively. Uncompressed 16-bit VGA needs 18.43 MB/s at 30 fps, exceeding this endpoint's ceiling of 15.36 MB/s. Both intervals had malformed packets and sequence gaps, so these statistics apply only to the sampled payloads. The inspector restored the crop, decimation, resolution and packing defaults.

## Both selectors in one USB request

The [grouped capture](captures/grouped.txt) sent both stream selectors in the same [parameter command](https://github.com/avin2/SensorKinect/blob/unstable/Source/XnDeviceSensorV2/XnHostProtocol.cpp#L1797-L1829). The camera acknowledged both values. With color selected on the first input, the second input continued to follow the selected depth packing. It sent 422,400 bytes per frame in 11-bit mode and 384,000 in 10-bit mode. Swapping the two requested sources put raw IR on the first input and left depth on the second.

The [format comparison](captures/formats.txt) held RGB constant and compared ordinary depth with the request for infrared on the second input. [Compressed depth](https://github.com/avin2/SensorKinect/blob/unstable/Include/XnStreamParams.h#L483-L498) produced 67,268–68,892 bytes per frame for depth and 67,460–69,224 bytes for the IR request. Both returned only depth packet flags on that input. Format 4 showed 312 and 313 sequence gaps respectively, with over 1,200 malformed packets in each observation. Those partial frames cannot establish an additional image source.

At 30 fps the measured uncompressed Bayer, IR and 11-bit depth payloads require 33.60 MB/s in total. The [endpoint descriptors](captures/qvga.txt) allow at most 30.72 MB/s before headers at high speed (two endpoints × 1,920 bytes × 8,000 intervals per second). Compression could reduce the bandwidth requirement. It did not expose a third stream.

## What the camera firmware shows

The [file inventory](captures/firmware.txt) contains two [camera applications](https://github.com/OpenNI/OpenNI2/blob/master/Source/Drivers/PS1080/PS1080Console/PS1080Console.cpp#L435-L495). The inventory version numbers are file metadata. The running camera separately reports firmware 5.1.0004. Both files include the USB product string Xbox NUI Camera. The inspection used the [file listing and read commands](https://github.com/OpenNI/OpenNI2/blob/master/Source/Drivers/PS1080/Sensor/XnHostProtocol.cpp#L2284-L2409). Neither image was executed, changed or flashed by the inspector.

The [offline inspector](tools/inspect_streams.py) checks for the same instruction patterns in each application. It treats the program as little-endian 16-bit words and checks the candidate parameter table against the [known stream selectors](https://github.com/avin2/SensorKinect/blob/unstable/Source/XnDeviceSensorV2/XnParams.h#L28-L39). The following addresses are word offsets into the program section.

| File version | Selector 5 entry | Color / IR helper | Selector 6 entry | Nonzero helper |
| --- | --- | --- | --- | --- |
| 01.01.2025 | 0x3080 | 0x9a14 | 0x2fc0 | 0x5bc6 |
| 01.02.0810 | 0x307a | 0xa024 | 0x2fba | 0x5da6 |

In each application, the selector 5 branches for values 1 and 3 appear to call one helper with arguments 0 and 1. Selector 6 appears to distinguish zero from nonzero at entry, with a single enable path. Selector 7 points to a short stub. This interpretation agrees with the USB captures. It is an inference from matching instruction patterns, not a complete disassembly or proof of the chip's physical limits. No verified camera firmware build and recovery procedure was found for this model.

## Output assignment and direct hardware access

The same offline inspector follows the three stream start calls to a shared helper. The table shows program word offsets. The inferred arguments are 0 for both image modes and 1 for depth. The helper compares the output index with 2. Although the packet constructor contains a third case, initialization only sets up indices 0 and 1 in the code examined.

| File version | RGB call | IR call | Depth call | Output helper | Initialization |
| --- | --- | --- | --- | --- | --- |
| 01.01.2025 | `0x30ca` | `0x3147` | `0x300b` | `0x4802` | `0x3fd8` |
| 01.02.0810 | `0x30c4` | `0x3141` | `0x3005` | `0x49e2` | `0x41b6` |

Both images contain a candidate host command table starting at data word `0x1e0`. The inspector checks the expected request lengths for six [PrimeSense commands](https://github.com/OpenNI/OpenNI2/blob/master/Source/Drivers/PS1080/Sensor/XnHostProtocol.h#L43-L70). The five words for Execute File (24) are zero in both images. No file execution was attempted. The register read entry exists, but the live camera rejected the request.

| Camera state | One-time request | Device reply |
| --- | --- | --- |
| RGB + depth, selectors 1 and 2 | Read AHB (20) at candidate image control address `0x2a003c08` | 2, invalid command |
| Idle, both selectors read back as 0 | Same register read | 2, invalid command |
| Idle, mode 1 | Set mode (6) to maintenance (2) | 5, invalid parameters |
| After the rejected change | Get mode (5) | Success, mode 1 |
| RGB + depth after restart | Read sensor ID via I²C (11) on bus 0, address `0x5d`, register 0 | 2, invalid command |

The [protocol definitions](https://github.com/OpenNI/OpenNI2/blob/master/Source/Drivers/PS1080/Sensor/XnHostProtocol.h#L158-L180) give the mode and reply codes. The register address is an inference from the application code. The failed read provides no evidence of what that address controls. Fixed parameters reported the IR/depth sensor on bus 0 at `0x5d` and color on bus 1 at `0x48`. These addresses alone cannot identify the sensor part or ribbon pinout.

No chip register or flash writes were attempted. After restoring the viewer, a three-second sample of its binary stream contained 91 distinct color frames and 91 distinct depth previews. Both requested layouts still require an independent source of raw IR while color runs.

## Why maintenance mode returns status 5

The [firmware inspection results](captures/streams.txt) show two independent checks of the requested mode in each application. The Set Mode handler and the current-mode parameter handler both appear to accept values below 5 whose bit is set in `0x1a`. The resulting set is 1 (normal operation), 3 (soft reset) and 4 (reboot). Maintenance is 2. Its bit is clear. The Set Mode handler takes the error branch before calling the internal mode setter. The reply helper emits status 5 and detail 0, matching the measured reply bytes `05 00 00 00`. The inferred check has no dependency on whether streams are running.

| File version | Set Mode entry | Parameter 0 entry | Rejection branch target | Error reply helper |
| --- | --- | --- | --- | --- |
| 01.01.2025 | `0x14f2` | `0x2e5e` | `0x1514` | `0x57ee` |
| 01.02.0810 | `0x14ec` | `0x2e58` | `0x150e` | `0x59ce` |

The [OpenNI2 Set Mode wrapper](https://github.com/OpenNI/OpenNI2/blob/115cf06c6efea32304182d293eca16ca883c9150/Source/Drivers/PS1080/Sensor/XnHostProtocol.cpp#L1707-L1724) returns success unconditionally. The camera's own response and follow-up Get Mode therefore matter. The [file inventory](captures/firmware.txt) also has no entry of [type 15, Maintenance](https://github.com/OpenNI/OpenNI2/blob/115cf06c6efea32304182d293eca16ca883c9150/Source/Drivers/PS1080/PS1080Console/PS1080Console.cpp#L437-L455). That observation alone cannot establish what the boot firmware supports.

The default settings, RGB sensor, depth sensor and processor files each have identical payloads across the two file versions. The processor file contains one apparent preset with key `0x011e` and 40 triples. Its only offset in the `0x3c00`–`0x3cff` range is `0x3c20`. No second image route was identified in these files. The mode rejection and image routing are separate findings. Entering maintenance would not by itself establish simultaneous RGB and raw IR support.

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
.driver/route_trace grouped
.driver/route_trace formats
.driver/route_trace regions
.driver/route_trace decimate
```

The routing command observes six channel selections for about 1.5 seconds each. The packing command observes five selections for about 1.1 seconds each. Each capture also allows time for stream setup. The selection lines show register writes in order. The readback lines show what the device acknowledged. Endpoint counts and sizes show what it actually sent.

The optional `qvga` command tries four starts at 30 fps, restores VGA and exits with a nonzero status if any start failed. Check the final readback for `color=1 infrared=1 depth=1`.

The `grouped` command sends both selectors together. The `formats` command compares compressed and 12-bit depth settings with each selector value. Run each separately with the viewer stopped.

The `regions` and `decimate` commands compare four selector assignments. The latter also samples 16-bit packets. Both need the initial default settings for the parameters they change. Check the restoration readbacks before returning to the viewer.

For read-only firmware inspection, run the following from the repository root with the camera free. The first command only prints inventory metadata. The next two save applications and stream presets locally with owner-only permissions and refuse to replace existing files. Skip those downloads when the files already exist. The Python step works offline. Keep the device binaries in the ignored `.driver` directory.

```sh
.driver/route_trace firmware
.driver/route_trace applications
.driver/route_trace presets
python3 tools/inspect_streams.py .driver/application-*.bin .driver/stream-preset-*.bin .driver/prime-processor-*.bin
```
