#include <stdio.h>
#include <libusb.h>

static void observe(struct libusb_transfer *transfer);

#define KINECT_TRANSFER_OBSERVER observe
#include "../kinect_usb.c"

typedef struct {
    unsigned transfers, transfer_errors, empty, nonempty, errors, bad;
    unsigned long bytes;
    unsigned flags[256];
    unsigned frames[16];
    unsigned sizes[16];
    unsigned changes[16];
    unsigned size[16];
    bool opened[16];
    uint32_t first_clock[16], last_clock[16];
} Stats;

static Stats samples[2];

static unsigned bits_depth = 11;
static bool packing;
static bool qvga;
static unsigned bits_capture[2];
static unsigned long count_values[2], max_values[2], mid_values[2], sums[2];
static unsigned long min_legal[2], all_ones[2];
static uint32_t previous[2], block[2];
static unsigned used[2];

static void process_payload(unsigned endpoint, const uint8_t *d, unsigned len, unsigned flag) {
    unsigned width = bits_capture[endpoint];
    if ((flag & 15) == FRAME_START) {
        used[endpoint] = 0;
        block[endpoint] = 0;
    }
    unsigned missing = (1u << width) - 1;
    for (unsigned index = PACKET_HEADER_SIZE; index < len; ++index) {
        block[endpoint] = (block[endpoint] << 8) | d[index];
        used[endpoint] += 8;
        if (used[endpoint] < width)
            continue;
        used[endpoint] -= width;
        uint32_t v = (block[endpoint] >> used[endpoint]) & missing;
        count_values[endpoint]++;
        if (v == missing)
            max_values[endpoint]++;
        if (v >= (missing + 1) / 2 && v != missing)
            mid_values[endpoint]++;
        if (v == missing && previous[endpoint] == missing)
            all_ones[endpoint]++;
        if (v != missing && previous[endpoint] != missing &&
            abs((int)v - (int)previous[endpoint]) <= 2)
            min_legal[endpoint]++;
        previous[endpoint] = v;
        sums[endpoint] += v;
    }
}

static void observe(struct libusb_transfer *transfer) {
    Stats *s = &samples[transfer->endpoint == DEPTH_ENDPOINT];
    s->transfers++;
    if (transfer->status != LIBUSB_TRANSFER_COMPLETED)
        s->transfer_errors++;
    for (int i = 0; i < transfer->num_iso_packets; i++) {
        struct libusb_iso_packet_descriptor *p = &transfer->iso_packet_desc[i];
        if (p->status != LIBUSB_TRANSFER_COMPLETED)
            s->errors++;
        if (!p->actual_length) {
            s->empty++;
            continue;
        }
        s->nonempty++;
        s->bytes += p->actual_length;
        uint8_t *d = libusb_get_iso_packet_buffer_simple(transfer, i);
        if (p->actual_length < PACKET_HEADER_SIZE || d[0] != 'R' || d[1] != 'B') {
            s->bad++;
            continue;
        }
        unsigned flag = d[3], type = flag >> 4;
        s->flags[flag]++;
        if ((flag & 15) == FRAME_START) {
            s->size[type] = 0;
            s->opened[type] = true;
        }
        if (!s->opened[type])
            continue;
        if (packing)
            process_payload(transfer->endpoint == DEPTH_ENDPOINT, d, p->actual_length, flag);
        s->size[type] += p->actual_length - PACKET_HEADER_SIZE;
        if ((flag & 15) == FRAME_END) {
            uint32_t stamp;
            memcpy(&stamp, d + 8, 4);
            if (!s->frames[type])
                s->first_clock[type] = stamp;
            if (s->frames[type] && s->sizes[type] != s->size[type])
                s->changes[type]++;
            s->frames[type]++;
            s->sizes[type] = s->size[type];
            s->last_clock[type] = stamp;
            s->opened[type] = false;
        }
    }
}

static void dump(void) {
    for (int i = 0; i < 2; ++i) {
        Stats *s = &samples[i];
        printf("ep=%02x xfers=%u failed=%u slots_empty=%u slots_used=%u failed_slots=%u bytes=%lu "
               "invalid=%u",
               0x81 + i, s->transfers, s->transfer_errors, s->empty, s->nonempty, s->errors,
               s->bytes, s->bad);
        for (int j = 0; j < 256; j++)
            if (s->flags[j])
                printf(" %02x:%u", j, s->flags[j]);
        for (int j = 0; j < 16; j++)
            if (s->frames[j])
                printf(" [type=%x frames=%u length=%u size_changes=%u ticks=%u..%u]", j,
                       s->frames[j], s->sizes[j], s->changes[j], s->first_clock[j],
                       s->last_clock[j]);
        puts("");
        if (count_values[i]) {
            double scale = 100.0 / count_values[i];
            printf("   %ubit mean=%.2f marker=%.2f%% above_mid=%.2f%% consecutive_markers=%.2f%% "
                   "nearby=%.2f%%\n",
                   bits_capture[i], sums[i] * scale / 100.0, scale * max_values[i],
                   scale * mid_values[i], scale * all_ones[i], scale * min_legal[i]);
        }
    }
}

static int read_info(KinectUsb *camera, int opcode, uint16_t address) {
    uint8_t command[10] = {'G', 'M'};
    uint16_t tag = ++camera->tag;
    put_u16(command + 2, opcode == 2 ? 1 : 0);
    put_u16(command + 4, opcode);
    put_u16(command + 6, tag);
    put_u16(command + 8, address);
    int size = opcode == 2 ? 10 : 8;
    int n = libusb_control_transfer(camera->device, 0x40, 0, 0, 0, command, size, 200);
    if (n != size)
        return -1;
    const struct timespec delay = {.tv_nsec = 40 * 1000 * 1000};
    nanosleep(&delay, NULL);
    uint8_t reply[512] = {0};
    n = libusb_control_transfer(camera->device, 0xc0, 0, 0, 0, reply, sizeof(reply), 200);
    if (n < 12 || reply[0] != 'R' || reply[1] != 'B' || get_u16(reply + 6) != tag ||
        get_u16(reply + 4) != opcode || get_u16(reply + 8) != 0)
        return -1;
    if (opcode == 0 && n >= 22) {
        printf("version=%u.%u.%04x chip=%04x%04x fpga=%04x system=%04x\n", reply[11], reply[10],
               get_u16(reply + 12), get_u16(reply + 16), get_u16(reply + 14), get_u16(reply + 18),
               get_u16(reply + 20));
    }
    return get_u16(reply + 10);
}

static int wait_data(KinectUsb *camera, double duration) {
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    double end = duration + now.tv_sec + 1e-9 * now.tv_nsec;
    do {
        int status = libusb_handle_events(camera->context);
        if (status < 0 && status != LIBUSB_ERROR_INTERRUPTED)
            return status;
        if (camera->error)
            return camera->error;
        clock_gettime(CLOCK_MONOTONIC, &now);
    } while (now.tv_sec + 1e-9 * now.tv_nsec < end);
    return 0;
}

static int route(KinectUsb *camera, int first, int second, bool reverse) {
    const uint16_t settings[][2] = {
        {VIDEO_ENABLE, 0},
        {DEPTH_ENABLE, 0},
        {0x0c, 0},
        {0x0d, qvga ? 0 : 1},
        {0x0e, 30},
        {0x47, 0},
        {0x19, 0},
        {0x1a, qvga ? 0 : 1},
        {0x1b, 30},
        {0x48, 0},
        {0x12, bits_depth == 11 ? 3 : 2},
        {0x13, qvga ? 0 : 1},
        {0x14, 30},
        {0x17, 0},
    };
    int rc;
    for (size_t i = 0; i < sizeof(settings) / sizeof(*settings); ++i) {
        rc = write_register(camera, settings[i][0], settings[i][1]);
        if (rc < 0) {
            fprintf(stderr, "Cannot set %02x=%d (%s)\n", settings[i][0], settings[i][1],
                    libusb_error_name(rc));
            return rc;
        }
    }
    if (qvga) {
        int color = read_info(camera, 2, 0x0d);
        int infrared = read_info(camera, 2, 0x1a);
        int depth = read_info(camera, 2, 0x13);
        printf("resolution readback color=%d infrared=%d depth=%d\n", color, infrared, depth);
    }
    uint16_t a = reverse ? DEPTH_ENABLE : VIDEO_ENABLE;
    uint16_t b = reverse ? VIDEO_ENABLE : DEPTH_ENABLE;
    printf("select %x=%d then %x=%d\n", a, reverse ? second : first, b, reverse ? first : second);
    const uint16_t controls[][2] = {{a, reverse ? second : first}, {b, reverse ? first : second}};
    for (size_t i = 0; i < 2; ++i) {
        rc = write_register(camera, controls[i][0], controls[i][1]);
        if (rc < 0) {
            printf("rejected %02x=%d status=%d error=%s\n", controls[i][0], controls[i][1],
                   camera->last_status, libusb_error_name(rc));
            return rc;
        }
    }
    if ((rc = wait_data(camera, 0.65)) < 0)
        return rc;
    int s0 = read_info(camera, 2, VIDEO_ENABLE);
    int s1 = read_info(camera, 2, DEPTH_ENABLE);
    printf("readback 05=%d 06=%d\n", s0, s1);
    if ((rc = wait_data(camera, 0.12)) < 0)
        return rc;
    memset(samples, 0, sizeof(samples));
    bits_capture[0] = first == 1 ? 8 : 10;
    bits_capture[1] = bits_depth;
    for (int i = 0; i < 2; ++i) {
        count_values[i] = max_values[i] = mid_values[i] = sums[i] = all_ones[i] = min_legal[i] = 0;
        previous[i] = 0;
    }

    rc = wait_data(camera, packing ? 1.10 : 1.50);
    dump();
    return rc;
}

static void descriptors(KinectUsb *camera) {
    libusb_device *dev = libusb_get_device(camera->device);
    struct libusb_config_descriptor *cfg;
    if (libusb_get_active_config_descriptor(dev, &cfg))
        return;
    for (int i = 0; i < cfg->bNumInterfaces; ++i) {
        const struct libusb_interface *it = cfg->interface + i;
        for (int j = 0; j < it->num_altsetting; ++j) {
            const struct libusb_interface_descriptor *a = it->altsetting + j;
            printf("interface=%d alternate=%d", a->bInterfaceNumber, a->bAlternateSetting);
            for (int k = 0; k < a->bNumEndpoints; ++k) {
                const struct libusb_endpoint_descriptor *ep = &a->endpoint[k];
                printf(" ep=%02x type=%d interval=%d max=%d", ep->bEndpointAddress,
                       ep->bmAttributes & 3, ep->bInterval,
                       libusb_get_max_iso_packet_size(dev, ep->bEndpointAddress));
            }
            puts("");
        }
    }
    libusb_free_config_descriptor(cfg);
}

int main(int argc, char **argv) {
    if (argc != 2 ||
        (strcmp(argv[1], "routing") && strcmp(argv[1], "packing") && strcmp(argv[1], "qvga"))) {
        fprintf(stderr, "Usage: %s routing|packing|qvga\n", argv[0]);
        return 2;
    }
    packing = !strcmp(argv[1], "packing");
    qvga = !strcmp(argv[1], "qvga");
    setvbuf(stdout, NULL, _IOLBF, 0);
    KinectUsb *camera = NULL;
    bits_capture[0] = 8;
    bits_capture[1] = 11;
    int rc = kinect_open(&camera);
    if (rc == 0) {
        descriptors(camera);
        read_info(camera, 0, 0);
        rc = start_transfers(camera, &camera->depth, DEPTH_ENDPOINT);
    }
    if (!rc) {
        camera->mode = KINECT_RGB;
        camera->depth.decoding = true;
        camera->depth.raw_size = DEPTH_PACKED_SIZE;
        if (qvga) {
            const int routes[][3] = {{1, 3, 0}, {1, 3, 1}, {3, 1, 0}, {3, 1, 1}};
            int failure = 0;
            for (size_t i = 0; i < sizeof(routes) / sizeof(*routes); ++i) {
                rc = route(camera, routes[i][0], routes[i][1], routes[i][2]);
                if (rc < 0) {
                    failure = rc;
                    if (camera->last_status <= 0)
                        break;
                }
            }
            rc = failure;
        } else if (packing) {
            rc = route(camera, 1, 2, true);
            if (!rc)
                rc = route(camera, 1, 3, false);
            if (!rc)
                rc = route(camera, 3, 2, true);
            bits_depth = 10;
            if (!rc)
                rc = route(camera, 1, 2, true);
            if (!rc)
                rc = route(camera, 1, 3, false);
        } else {
            rc = route(camera, 1, 2, true);
            if (!rc)
                rc = route(camera, 3, 2, true);
            if (!rc)
                rc = route(camera, 1, 3, false);
            if (!rc)
                rc = route(camera, 1, 3, true);
            if (!rc)
                rc = route(camera, 3, 1, false);
            if (!rc)
                rc = route(camera, 3, 1, true);
        }
    }
    if (rc)
        fprintf(stderr, "device: %s\n", libusb_error_name(rc));
    if (camera && camera->claimed) {
        write_register(camera, VIDEO_ENABLE, 0);
        write_register(camera, DEPTH_ENABLE, 0);
        write_register(camera, 0x12, 3);
        if (qvga) {
            write_register(camera, 0x0d, 1);
            write_register(camera, 0x1a, 1);
            write_register(camera, 0x13, 1);
            int color = read_info(camera, 2, 0x0d);
            int infrared = read_info(camera, 2, 0x1a);
            int depth = read_info(camera, 2, 0x13);
            printf("restored resolution color=%d infrared=%d depth=%d\n", color, infrared, depth);
            if (color != 1 || infrared != 1 || depth != 1)
                rc = LIBUSB_ERROR_IO;
        }
    }
    kinect_close(camera);
    return rc != 0;
}
