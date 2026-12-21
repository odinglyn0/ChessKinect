#ifndef KINECT_USB_H
#define KINECT_USB_H

#include <stddef.h>
#include <stdint.h>

typedef struct KinectUsb KinectUsb;

enum KinectVideoMode {
    KINECT_RGB,
    KINECT_IR,
    KINECT_DEPTH,
};

int kinect_open(KinectUsb **camera);
int kinect_set_mode(KinectUsb *camera, enum KinectVideoMode mode);
int kinect_set_depth(KinectUsb *camera, int enabled);
int kinect_receive(KinectUsb *camera, uint8_t *pixels, size_t capacity,
                   int *mode, uint64_t *received_ns);
int kinect_close(KinectUsb *camera);
const char *kinect_error_name(int error);

#endif
