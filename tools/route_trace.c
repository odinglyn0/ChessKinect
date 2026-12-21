#include <stdio.h>
#include <sys/stat.h>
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
    unsigned shifted_headers, sequence_gaps, bad_bytes, short_slots;
    unsigned min_size[16], max_size[16];
    uint8_t expected;
    bool has_sequence;
    bool opened[16];
    uint32_t first_clock[16], last_clock[16];
} Stats;

static Stats samples[2];

static bool packing;
static bool qvga;
static bool grouped;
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
            s->bad_bytes += p->actual_length;
            if (p->actual_length < PACKET_HEADER_SIZE)
                s->short_slots++;
            for (unsigned j = 1; j + PACKET_HEADER_SIZE <= p->actual_length; ++j) {
                if (d[j] == 'R' && d[j + 1] == 'B' && (d[j + 3] & 0xf0) == DEPTH_FLAGS) {
                    s->shifted_headers++;
                    break;
                }
            }
            continue;
        }
        if (s->has_sequence && s->expected != d[5])
            ++s->sequence_gaps;
        s->expected = d[5] + 1;
        s->has_sequence = true;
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
            if (!s->frames[type] || s->size[type] < s->min_size[type])
                s->min_size[type] = s->size[type];
            if (s->size[type] > s->max_size[type])
                s->max_size[type] = s->size[type];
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
        if (s->bad || s->sequence_gaps) {
            printf("   invalid_bytes=%u short_slots=%u shifted_headers=%u sequence_gaps=%u\n",
                   s->bad_bytes, s->short_slots, s->shifted_headers, s->sequence_gaps);
        }
        for (int j = 0; j < 16; ++j) {
            if (s->changes[j])
                printf("   type=%x min=%u max=%u\n", j, s->min_size[j], s->max_size[j]);
        }
        if (count_values[i]) {
            double scale = 100.0 / count_values[i];
            printf("   %ubit mean=%.2f marker=%.2f%% above_mid=%.2f%% consecutive_markers=%.2f%% "
                   "nearby=%.2f%%\n",
                   bits_capture[i], sums[i] * scale / 100.0, scale * max_values[i],
                   scale * mid_values[i], scale * all_ones[i], scale * min_legal[i]);
        }
    }
}

enum { GET_FILE = 16, GET_FILE_LIST = 19, APPLICATION = 6, ENTRY_SIZE = 22 };

static int read_reply(KinectUsb *camera, int opcode, uint16_t address, uint32_t offset,
                      uint8_t reply[512]) {
    uint8_t command[14] = {'G', 'M'};
    uint16_t tag = ++camera->tag;
    int words = opcode == GET_FILE ? 3 : (opcode ? 1 : 0);
    put_u16(command + 2, words);
    put_u16(command + 4, opcode);
    put_u16(command + 6, tag);
    put_u16(command + 8, address);
    put_u16(command + 10, (uint16_t)offset);
    put_u16(command + 12, (uint16_t)(offset >> 16));
    int size = 8 + words * 2;
    int n = libusb_control_transfer(camera->device, 0x40, 0, 0, 0, command, size, 200);
    if (n != size)
        return n < 0 ? n : LIBUSB_ERROR_IO;
    const struct timespec delay = {.tv_nsec = (opcode == GET_FILE ? 10 : 40) * 1000 * 1000};
    nanosleep(&delay, NULL);
    n = libusb_control_transfer(camera->device, 0xc0, 0, 0, 0, reply, 512, 200);
    if (n < 0)
        return n;
    if (n < 10 || reply[0] != 'R' || reply[1] != 'B' || get_u16(reply + 6) != tag ||
        get_u16(reply + 4) != opcode || get_u16(reply + 2) * 2 + 8 != n) {
        fprintf(stderr, "request=%d invalid reply length=%d\n", opcode, n);
        return LIBUSB_ERROR_IO;
    }
    if (get_u16(reply + 8)) {
        printf("read request %d rejected status=%d\n", opcode, get_u16(reply + 8));
        return LIBUSB_ERROR_NOT_SUPPORTED;
    }
    return n;
}

static int read_info(KinectUsb *camera, int opcode, uint16_t address) {
    uint8_t reply[512];
    int n = read_reply(camera, opcode, address, 0, reply);
    if (n < 12)
        return -1;
    if (opcode == 0 && n >= 22) {
        printf("version=%u.%u.%04x chip=%04x%04x fpga=%04x system=%04x\n", reply[11], reply[10],
               get_u16(reply + 12), get_u16(reply + 16), get_u16(reply + 14), get_u16(reply + 18),
               get_u16(reply + 20));
    }
    return get_u16(reply + 10);
}

static int read_application(KinectUsb *camera, uint16_t id, unsigned words, const uint8_t *header) {
    if (!words || words > 524288)
        return LIBUSB_ERROR_OVERFLOW;
    size_t size = words * 2;
    uint8_t *image = malloc(size + 6);
    if (!image)
        return LIBUSB_ERROR_NO_MEM;
    size_t used = 0;
    for (;;) {
        uint8_t reply[512];
        int n = read_reply(camera, GET_FILE, id, used / 2, reply);
        if (n == 10 && used == size + 6 && !memcmp(image, header, 6))
            break;
        if (n <= 10 || (size_t)(n - 10) > size + 6 - used) {
            fprintf(stderr, "application %u stopped at %zu of %zu bytes, reply=%d\n",
                    id, used, size, n);
            free(image);
            return n < 0 ? n : LIBUSB_ERROR_IO;
        }
        memcpy(image + used, reply + 10, n - 10);
        used += n - 10;
    }
    char name[64];
    snprintf(name, sizeof(name), ".driver/application-%u.bin", id);
    FILE *target = fopen(name, "wbx");
    if (!target) {
        perror(name);
        free(image);
        return LIBUSB_ERROR_IO;
    }
    size_t written = fwrite(image, 1, used, target);
    free(image);
    if (fclose(target) || written != used) {
        remove(name);
        return LIBUSB_ERROR_IO;
    }
    printf("saved %s bytes=%zu reported=%zu\n", name, written, size);
    return LIBUSB_SUCCESS;
}

static int firmware_inventory(KinectUsb *camera, bool save_applications) {
    if (read_info(camera, 0, 0) < 0)
        return LIBUSB_ERROR_IO;
    unsigned next = 0;
    for (unsigned page = 0; page < 8; ++page) {
        uint8_t reply[512];
        int n = read_reply(camera, GET_FILE_LIST, next, 0, reply);
        if (n < 0)
            return n;
        if (n == 10)
            return LIBUSB_SUCCESS;
        if ((n - 10) % ENTRY_SIZE)
            return LIBUSB_ERROR_IO;
        for (int pos = 10; pos < n; pos += ENTRY_SIZE) {
            const uint8_t *entry = reply + pos;
            unsigned id = get_u16(entry);
            unsigned type = get_u16(entry + 2);
            if (id < next)
                return LIBUSB_ERROR_IO;
            next = id + 1;
            if ((type >= 2 && type <= 6) || type == 8 || type == 15 || type == 17) {
                unsigned words = get_u16(entry + 12) | ((unsigned)get_u16(entry + 14) << 16);
                printf("type=%u version=%02x.%02x.%04x words=%u read_only=%d\n",
                       type, entry[7], entry[6], get_u16(entry + 4), words,
                       !!(get_u16(entry + 18) & 0x8000));
                if (save_applications && type == APPLICATION) {
                    int result = read_application(camera, id, words, entry + 2);
                    if (result)
                        return result;
                }
            }
        }
        if (next > UINT16_MAX)
            return LIBUSB_SUCCESS;
    }
    return LIBUSB_ERROR_OVERFLOW;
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

typedef struct {
    uint16_t video;
    uint16_t depth;
    bool reverse;
    uint16_t format;
} Route;

static int route(KinectUsb *camera, Route selection) {
    uint16_t first = selection.video;
    uint16_t second = selection.depth;
    bool reverse = selection.reverse;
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
        {0x12, selection.format},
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
    const uint16_t controls[][2] = {{a, reverse ? second : first}, {b, reverse ? first : second}};
    printf("select %x=%d %s %x=%d\n", a, controls[0][1], grouped ? "with" : "then", b, controls[1][1]);
    int step = grouped ? 2 : 1;
    for (int i = 0; i < 2; i += step) {
        rc = write_parameters(camera, controls + i, step);
        if (rc < 0) {
            if (grouped)
                printf("rejected pair status=%d error=%s\n", camera->last_status, libusb_error_name(rc));
            else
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
    if (s0 < 0 || s1 < 0)
        return LIBUSB_ERROR_IO;
    if (grouped) {
        int format = read_info(camera, 2, 0x12);
        printf("readback depth_format=%d\n", format);
        if (format < 0)
            return LIBUSB_ERROR_IO;
    }
    if ((rc = wait_data(camera, 0.12)) < 0)
        return rc;
    memset(samples, 0, sizeof(samples));
    bits_capture[0] = first == 1 ? 8 : 10;
    bits_capture[1] = selection.format + 8;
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
    if (argc != 2 || (strcmp(argv[1], "routing") && strcmp(argv[1], "packing") &&
                      strcmp(argv[1], "qvga") && strcmp(argv[1], "grouped") &&
                      strcmp(argv[1], "firmware") && strcmp(argv[1], "applications") &&
                      strcmp(argv[1], "formats"))) {
        fprintf(stderr, "Usage: %s routing|packing|qvga|grouped|formats|firmware|applications\n", argv[0]);
        return 2;
    }
    packing = !strcmp(argv[1], "packing");
    qvga = !strcmp(argv[1], "qvga");
    bool formats = !strcmp(argv[1], "formats");
    grouped = !strcmp(argv[1], "grouped") || formats;
    setvbuf(stdout, NULL, _IOLBF, 0);
    KinectUsb *camera = NULL;
    if (!strcmp(argv[1], "firmware") || !strcmp(argv[1], "applications")) {
        umask(0077);
        int result = claim_camera(&camera);
        if (!result)
            result = firmware_inventory(camera, !strcmp(argv[1], "applications"));
        kinect_close(camera);
        if (result)
            fprintf(stderr, "firmware inventory: %s\n", libusb_error_name(result));
        return result != 0;
    }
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
        const Route routing[] = {
            {1, 2, true, 3}, {3, 2, true, 3}, {1, 3, false, 3},
            {1, 3, true, 3}, {3, 1, false, 3}, {3, 1, true, 3}
        };
        const Route packing_pairs[] = {
            {1, 2, true, 3}, {1, 3, false, 3}, {3, 2, true, 3},
            {1, 2, true, 2}, {1, 3, false, 2}
        };
        const Route grouped_pairs[] = {
            {1, 2, false, 3}, {1, 3, false, 3}, {1, 3, true, 3}, {3, 1, false, 3},
            {1, 3, false, 2}, {1, 3, false, 4}, {1, 3, false, 1}
        };
        const Route format_pairs[] = {
            {1, 2, false, 4}, {1, 3, false, 4}, {1, 2, false, 1}, {1, 3, false, 1}
        };
        const Route *routes = routing;
        size_t count = sizeof(routing) / sizeof(*routing);
        if (qvga) {
            routes += 2;
            count -= 2;
        } else if (formats) {
            routes = format_pairs;
            count = sizeof(format_pairs) / sizeof(*format_pairs);
        } else if (grouped) {
            routes = grouped_pairs;
            count = sizeof(grouped_pairs) / sizeof(*grouped_pairs);
        } else if (packing) {
            routes = packing_pairs;
            count = sizeof(packing_pairs) / sizeof(*packing_pairs);
        }
        for (size_t i = 0; i < count; ++i) {
            if (grouped) {
                printf("request depth_format=%d\n", routes[i].format);
                packing = !formats && routes[i].format != 1;
            }
            int result = route(camera, routes[i]);
            if (result < 0) {
                rc = result;
                if (camera->last_status <= 0 || !(qvga || (grouped && !formats && i > 0)))
                    break;
            }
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
