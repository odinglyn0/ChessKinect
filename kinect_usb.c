#include "kinect_usb.h"

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <libusb.h>

enum {
    MICROSOFT_VENDOR = 0x045e,
    XBOX_360_CAMERA = 0x02ae,
    CAMERA_INTERFACE = 0,
    VIDEO_ENDPOINT = 0x81,
    DEPTH_ENDPOINT = 0x82,
    VIDEO_ENABLE = 0x05,
    DEPTH_ENABLE = 0x06,
    WRITE_REGISTER = 0x03,
    PACKET_HEADER_SIZE = 12,
    VIDEO_FLAGS = 0x80,
    DEPTH_FLAGS = 0x70,
    FRAME_START = 1,
    FRAME_CONTINUE = 2,
    FRAME_END = 5,
    TRANSFER_COUNT = 5,
    PACKETS_PER_TRANSFER = 128,
    FRAME_WIDTH = 640,
    RGB_HEIGHT = 480,
    IR_HEIGHT = 488,
    IR_PACKED_SIZE = FRAME_WIDTH * IR_HEIGHT * 5 / 4,
    DEPTH_PIXELS = FRAME_WIDTH * RGB_HEIGHT,
    DEPTH_PACKED_SIZE = DEPTH_PIXELS * 11 / 8,
    DEPTH_MISSING = 2047,
};

typedef struct {
    bool decoding;
    bool collecting;
    bool ready;
    uint64_t received_ns;
    uint8_t expected_sequence;
    uint8_t flags;
    size_t written;
    size_t raw_size;
    uint8_t *assembly;
    uint8_t *complete;
    uint8_t buffers[2][DEPTH_PACKED_SIZE];
    struct libusb_transfer *transfers[TRANSFER_COUNT];
} CameraStream;

struct KinectUsb {
    libusb_context *context;
    libusb_device_handle *device;
    CameraStream video;
    CameraStream depth;
    bool claimed;
    bool closing;
    int in_flight;
    int error;
    int mode;
    uint16_t tag;
    int last_status;
    uint16_t disparity[DEPTH_PIXELS];
};

static void put_u16(uint8_t *buffer, uint16_t value) {
    buffer[0] = (uint8_t)value;
    buffer[1] = (uint8_t)(value >> 8);
}

static uint16_t get_u16(const uint8_t *buffer) {
    return (uint16_t)(buffer[0] | (buffer[1] << 8));
}

static int write_parameters(KinectUsb *camera, const uint16_t settings[][2], int count) {
    camera->last_status = -1;
    if (count < 1 || count > 2)
        return LIBUSB_ERROR_INVALID_PARAM;
    uint8_t command[16] = {'G', 'M'};
    const int size = 8 + count * 4;
    uint16_t tag = ++camera->tag;
    put_u16(command + 2, count * 2);
    put_u16(command + 4, WRITE_REGISTER);
    put_u16(command + 6, tag);
    for (int i = 0; i < count; ++i) {
        put_u16(command + 8 + i * 4, settings[i][0]);
        put_u16(command + 10 + i * 4, settings[i][1]);
    }
    int length = libusb_control_transfer(camera->device, 0x40, 0, 0, 0,
                                         command, size, 200);
    if (length != size) {
        return length < 0 ? length : LIBUSB_ERROR_IO;
    }

    const struct timespec reply_delay = {.tv_nsec = 20 * 1000 * 1000};
    for (int attempt = 0; attempt < 8; ++attempt) {
        uint8_t reply[512];
        nanosleep(&reply_delay, NULL);
        length = libusb_control_transfer(camera->device, 0xc0, 0, 0, 0,
                                         reply, sizeof(reply), 200);
        if (length < 0) {
            return length;
        }
        if (length >= 10 && reply[0] == 'R' && reply[1] == 'B' &&
            get_u16(reply + 4) == WRITE_REGISTER && get_u16(reply + 6) == tag) {
            camera->last_status = get_u16(reply + 8);
            return length == 10 && get_u16(reply + 2) == 1 && camera->last_status == 0
                       ? LIBUSB_SUCCESS : LIBUSB_ERROR_IO;
        }
    }
    return LIBUSB_ERROR_TIMEOUT;
}

static int write_register(KinectUsb *camera, uint16_t address, uint16_t value) {
    const uint16_t setting[][2] = {{address, value}};
    return write_parameters(camera, setting, 1);
}

static void collect_packet(CameraStream *stream, const uint8_t *packet, size_t length) {
    if (length <= PACKET_HEADER_SIZE || packet[0] != 'R' || packet[1] != 'B') {
        return;
    }
    if ((packet[3] & 0xf0) != stream->flags) {
        return;
    }
    uint8_t flag = packet[3] & 0x0f;
    uint8_t sequence = packet[5];
    if (flag == FRAME_START) {
        stream->collecting = true;
        stream->written = 0;
        stream->expected_sequence = sequence;
    }
    size_t payload_size = length - PACKET_HEADER_SIZE;
    if (!stream->collecting || sequence != stream->expected_sequence ||
        (flag != FRAME_START && flag != FRAME_CONTINUE && flag != FRAME_END) ||
        payload_size > stream->raw_size - stream->written) {
        stream->collecting = false;
        return;
    }
    ++stream->expected_sequence;
    memcpy(stream->assembly + stream->written, packet + PACKET_HEADER_SIZE, payload_size);
    stream->written += payload_size;
    if (flag == FRAME_END) {
        stream->collecting = false;
        if (stream->written == stream->raw_size) {
            struct timespec finished;
            if (clock_gettime(CLOCK_MONOTONIC, &finished) < 0) {
                return;
            }
            stream->received_ns = (uint64_t)finished.tv_sec * 1000000000 + finished.tv_nsec;
            uint8_t *previous = stream->complete;
            stream->complete = stream->assembly;
            stream->assembly = previous;
            stream->ready = true;
        }
    }
}

static void video_transfer(struct libusb_transfer *transfer) {
    KinectUsb *camera = transfer->user_data;
#ifdef KINECT_TRANSFER_OBSERVER
    KINECT_TRANSFER_OBSERVER(transfer);
#endif
    --camera->in_flight;
    if (camera->closing) {
        return;
    }
    if (transfer->status == LIBUSB_TRANSFER_NO_DEVICE) {
        camera->error = LIBUSB_ERROR_NO_DEVICE;
        return;
    }
    CameraStream *stream = transfer->endpoint == DEPTH_ENDPOINT ? &camera->depth : &camera->video;
    if (transfer->status == LIBUSB_TRANSFER_COMPLETED && stream->decoding) {
        for (int index = 0; index < transfer->num_iso_packets; ++index) {
            const struct libusb_iso_packet_descriptor *packet = &transfer->iso_packet_desc[index];
            if (packet->status == LIBUSB_TRANSFER_COMPLETED && packet->actual_length != 0) {
                collect_packet(stream, libusb_get_iso_packet_buffer_simple(transfer, index),
                               packet->actual_length);
            }
        }
    }
    int result = libusb_submit_transfer(transfer);
    if (result < 0) {
        camera->error = result;
        return;
    }
    ++camera->in_flight;
}

static int start_transfers(KinectUsb *camera, CameraStream *stream, uint8_t endpoint) {
    stream->assembly = stream->buffers[0];
    stream->complete = stream->buffers[1];
    stream->flags = endpoint == DEPTH_ENDPOINT ? DEPTH_FLAGS : VIDEO_FLAGS;
    int packet_size = libusb_get_max_iso_packet_size(libusb_get_device(camera->device), endpoint);
    if (packet_size <= PACKET_HEADER_SIZE) {
        return packet_size < 0 ? packet_size : LIBUSB_ERROR_IO;
    }
    int bytes = packet_size * PACKETS_PER_TRANSFER;
    for (int index = 0; index < TRANSFER_COUNT; ++index) {
        struct libusb_transfer *transfer = libusb_alloc_transfer(PACKETS_PER_TRANSFER);
        if (!transfer) {
            return LIBUSB_ERROR_NO_MEM;
        }
        stream->transfers[index] = transfer;
        uint8_t *buffer = malloc((size_t)bytes);
        if (!buffer) {
            return LIBUSB_ERROR_NO_MEM;
        }
        libusb_fill_iso_transfer(transfer, camera->device, endpoint, buffer, bytes,
                                PACKETS_PER_TRANSFER, video_transfer, camera, 0);
        libusb_set_iso_packet_lengths(transfer, (unsigned int)packet_size);
        transfer->flags = LIBUSB_TRANSFER_FREE_BUFFER;
        int result = libusb_submit_transfer(transfer);
        if (result < 0) {
            return result;
        }
        ++camera->in_flight;
    }
    return LIBUSB_SUCCESS;
}

static int configure_stream(KinectUsb *camera, const uint16_t registers[][2], size_t count) {
    for (size_t index = 0; index < count; ++index) {
        int result = write_register(camera, registers[index][0], registers[index][1]);
        if (result < 0) {
            return result;
        }
    }
    return LIBUSB_SUCCESS;
}

static int claim_camera(KinectUsb **result) {
    if (!result) {
        return LIBUSB_ERROR_INVALID_PARAM;
    }
    *result = NULL;
    KinectUsb *camera = calloc(1, sizeof(*camera));
    if (!camera) {
        return LIBUSB_ERROR_NO_MEM;
    }
    *result = camera;
    camera->mode = -1;
    struct timespec now;
    if (clock_gettime(CLOCK_MONOTONIC, &now) == 0) {
        camera->tag = (uint16_t)now.tv_nsec;
    }
    int status = libusb_init(&camera->context);
    if (status < 0) {
        return status;
    }
    camera->device = libusb_open_device_with_vid_pid(camera->context, MICROSOFT_VENDOR, XBOX_360_CAMERA);
    if (!camera->device) {
        return LIBUSB_ERROR_NO_DEVICE;
    }
    status = libusb_claim_interface(camera->device, CAMERA_INTERFACE);
    if (status < 0) {
        return status;
    }
    camera->claimed = true;
    return LIBUSB_SUCCESS;
}

int kinect_open(KinectUsb **result) {
    int status = claim_camera(result);
    if (status < 0)
        return status;
    KinectUsb *camera = *result;
    const uint16_t reset[][2] = {{VIDEO_ENABLE, 0}, {DEPTH_ENABLE, 0}};
    status = configure_stream(camera, reset, sizeof(reset) / sizeof(*reset));
    if (status < 0) {
        return status;
    }
    return start_transfers(camera, &camera->video, VIDEO_ENDPOINT);
}

int kinect_set_mode(KinectUsb *camera, enum KinectVideoMode mode) {
    if (!camera || !camera->claimed || (mode != KINECT_RGB && mode != KINECT_IR)) {
        return LIBUSB_ERROR_INVALID_PARAM;
    }
    if (camera->mode == (int)mode) {
        return LIBUSB_SUCCESS;
    }
    camera->video.decoding = false;
    camera->video.collecting = false;
    camera->video.ready = false;
    if (camera->mode != -1) {
        int stopped = write_register(camera, VIDEO_ENABLE, 0);
        if (stopped < 0) {
            return stopped;
        }
    }
    const uint16_t rgb[][2] = {
        {0x0c, 0}, {0x0d, 1}, {0x0e, 30}, {VIDEO_ENABLE, 1}, {0x47, 0},
    };
    const uint16_t infrared[][2] = {
        {0x19, 0}, {0x1a, 1}, {0x1b, 30}, {0x105, 0}, {VIDEO_ENABLE, 3}, {0x48, 0},
    };
    int started = mode == KINECT_RGB
                      ? configure_stream(camera, rgb, sizeof(rgb) / sizeof(*rgb))
                      : configure_stream(camera, infrared, sizeof(infrared) / sizeof(*infrared));
    if (started < 0) {
        return started;
    }
    camera->video.raw_size = mode == KINECT_RGB ? FRAME_WIDTH * RGB_HEIGHT : IR_PACKED_SIZE;
    camera->mode = mode;
    camera->video.decoding = true;
    return LIBUSB_SUCCESS;
}

int kinect_set_depth(KinectUsb *camera, int enabled) {
    if (!camera || !camera->claimed) {
        return LIBUSB_ERROR_INVALID_PARAM;
    }
    CameraStream *depth = &camera->depth;
    if (depth->decoding == (bool)enabled) {
        return LIBUSB_SUCCESS;
    }
    if (enabled && !depth->transfers[0]) {
        const uint16_t registers[][2] = {
            {0x105, 0}, {0x12, 3}, {0x13, 1}, {0x14, 30}, {0x17, 0},
        };
        int result = configure_stream(camera, registers, sizeof(registers) / sizeof(*registers));
        if (result < 0) {
            return result;
        }
        result = start_transfers(camera, depth, DEPTH_ENDPOINT);
        if (result < 0) {
            return result;
        }
    }
    int result = write_register(camera, DEPTH_ENABLE, enabled ? 2 : 0);
    if (result < 0) {
        return result;
    }
    depth->collecting = false;
    depth->ready = false;
    depth->raw_size = DEPTH_PACKED_SIZE;
    depth->decoding = enabled;
    return LIBUSB_SUCCESS;
}

static void demosaic(const uint8_t *source, uint8_t *rgb) {
    for (int y = 0; y < RGB_HEIGHT; ++y) {
        const uint8_t *row = source + y * FRAME_WIDTH;
        const uint8_t *above = y == 0 ? row + FRAME_WIDTH : row - FRAME_WIDTH;
        const uint8_t *below = y == RGB_HEIGHT - 1 ? above : row + FRAME_WIDTH;
        for (int x = 0; x < FRAME_WIDTH; ++x) {
            int left = x == 0 ? 1 : x - 1;
            int right = x == FRAME_WIDTH - 1 ? left : x + 1;
            int horizontal = row[left] + row[right];
            int vertical = above[x] + below[x];
            if ((x & 1) == (y & 1)) {
                rgb[0] = (uint8_t)(((y & 1) ? vertical : horizontal) / 2);
                rgb[1] = row[x];
                rgb[2] = (uint8_t)(((y & 1) ? horizontal : vertical) / 2);
            } else {
                uint8_t diagonal = (uint8_t)((above[left] + above[right] + below[left] + below[right]) / 4);
                rgb[0] = (y & 1) ? diagonal : row[x];
                rgb[1] = (uint8_t)((horizontal + vertical) / 4);
                rgb[2] = (y & 1) ? row[x] : diagonal;
            }
            rgb += 3;
        }
    }
}

static void unpack_infrared(const uint8_t *packed, uint8_t *gray) {
    for (size_t offset = 0; offset < IR_PACKED_SIZE; offset += 5) {
        const uint8_t *group = packed + offset;
        gray[0] = group[0];
        gray[1] = (uint8_t)((group[1] << 2) | (group[2] >> 6));
        gray[2] = (uint8_t)((group[2] << 4) | (group[3] >> 4));
        gray[3] = (uint8_t)((group[3] << 6) | (group[4] >> 2));
        gray += 4;
    }
}

static void unpack_depth(KinectUsb *camera, uint8_t *pixels) {
    const uint8_t *packed = camera->depth.complete;
    uint32_t histogram[DEPTH_MISSING + 1] = {0};
    uint32_t bits = 0;
    int available = 0;
    for (size_t i = 0; i < DEPTH_PIXELS; ++i) {
        while (available < 11) {
            bits = (bits << 8) | *packed++;
            available += 8;
        }
        available -= 11;
        uint16_t value = (bits >> available) & 0x7ff;
        camera->disparity[i] = value;
        ++histogram[value];
    }
    uint32_t valid = DEPTH_PIXELS - histogram[DEPTH_MISSING];
    if (!valid) {
        memset(pixels, 0, DEPTH_PIXELS);
        return;
    }
    uint32_t nearer = 0;
    for (int i = 0; i < DEPTH_MISSING; ++i) {
        uint32_t count = histogram[i];
        histogram[i] = 255 - 225 * (nearer + count / 2) / valid;
        nearer += count;
    }
    histogram[DEPTH_MISSING] = 0;
    for (size_t i = 0; i < DEPTH_PIXELS; ++i) {
        pixels[i] = (uint8_t)histogram[camera->disparity[i]];
    }
}

int kinect_receive(KinectUsb *camera, uint8_t *pixels, size_t capacity,
                   int *mode, uint64_t *received_ns) {
    if (!camera || !pixels || !mode || !received_ns || !camera->video.decoding) {
        return LIBUSB_ERROR_INVALID_PARAM;
    }
    CameraStream *video = &camera->video;
    CameraStream *depth = &camera->depth;
    while (!video->ready && !depth->ready && !camera->error) {
        int status = libusb_handle_events(camera->context);
        if (status < 0 && status != LIBUSB_ERROR_INTERRUPTED) {
            return status;
        }
    }
    if (camera->error) {
        return camera->error;
    }

    if (depth->ready && (!video->ready || depth->received_ns < video->received_ns)) {
        if (capacity < DEPTH_PIXELS) {
            return LIBUSB_ERROR_OVERFLOW;
        }
        *mode = KINECT_DEPTH;
        *received_ns = depth->received_ns;
        depth->ready = false;
        unpack_depth(camera, pixels);
        return DEPTH_PIXELS;
    }

    size_t size = camera->mode == KINECT_RGB ? FRAME_WIDTH * RGB_HEIGHT * 3 : FRAME_WIDTH * IR_HEIGHT;
    if (capacity < size) {
        return LIBUSB_ERROR_OVERFLOW;
    }
    *mode = camera->mode;
    *received_ns = video->received_ns;
    video->ready = false;
    if (camera->mode == KINECT_RGB) {
        demosaic(video->complete, pixels);
    } else {
        unpack_infrared(video->complete, pixels);
    }
    return (int)size;
}

int kinect_close(KinectUsb *camera) {
    if (!camera) {
        return LIBUSB_SUCCESS;
    }
    if (!camera->closing) {
        camera->closing = true;
        if (camera->claimed && camera->mode != -1) {
            write_register(camera, VIDEO_ENABLE, 0);
        }
        if (camera->claimed && camera->depth.decoding) {
            write_register(camera, DEPTH_ENABLE, 0);
        }
        for (int index = 0; index < TRANSFER_COUNT; ++index) {
            if (camera->video.transfers[index]) {
                libusb_cancel_transfer(camera->video.transfers[index]);
            }
            if (camera->depth.transfers[index]) {
                libusb_cancel_transfer(camera->depth.transfers[index]);
            }
        }
    }
    while (camera->in_flight) {
        int status = libusb_handle_events(camera->context);
        if (status < 0 && status != LIBUSB_ERROR_INTERRUPTED) {
            return status;
        }
    }
    for (int index = 0; index < TRANSFER_COUNT; ++index) {
        libusb_free_transfer(camera->video.transfers[index]);
        libusb_free_transfer(camera->depth.transfers[index]);
    }
    if (camera->claimed) {
        libusb_release_interface(camera->device, CAMERA_INTERFACE);
    }
    if (camera->device) {
        libusb_close(camera->device);
    }
    if (camera->context) {
        libusb_exit(camera->context);
    }
    free(camera);
    return LIBUSB_SUCCESS;
}

const char *kinect_error_name(int error) {
    return libusb_error_name(error);
}
