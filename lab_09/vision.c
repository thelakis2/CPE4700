#include <stdbool.h>
#define _GNU_SOURCE
#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>

#include "target_gen.h"
#include "vision.h"

#define FRAME_W 640
#define FRAME_H 360
#define PIXEL_STEP 2

static GstElement *pipeline;
static GstElement *appsink;
static GstElement *overlay;
static pthread_t worker;
static atomic_bool worker_run;
static pthread_mutex_t result_lock = PTHREAD_MUTEX_INITIALIZER;
static vision_result_t latest;

static void analyze(const guint8 *data, int width, int height, int stride,
                    double *red_pct, double *green_pct)
{
    long red_count = 0;
    long green_count = 0;
    long total = 0;

    for (int y = 0; y < height; y += PIXEL_STEP) {
        const guint8 *row = data + (size_t)y * stride;
        for (int x = 0; x < width; x += PIXEL_STEP) {
            int b = row[x * 4];
            int g = row[x * 4 + 1];
            int r = row[x * 4 + 2];

            if (r > 100 && r > (1.4 * g) && r > (1.4 * b))
                red_count++;
            if (g > 90 && g > (1.3 * r) && g > (1.2 * b))
                green_count++;
            total++;
        }
    }
    *red_pct = 100.0 * red_count / total;
    *green_pct = 100.0 * green_count / total;
}

static void *vision_worker(void *arg)
{
    (void)arg;

    cpu_set_t set;
    CPU_ZERO(&set);
    for (int cpu = 0; cpu < 4; cpu++)
        CPU_SET(cpu, &set);
    pthread_setaffinity_np(pthread_self(), sizeof(set), &set);

    long frame_count = 0;
    long misses = 0;
    GstBus *bus = gst_element_get_bus(pipeline);

    while (atomic_load(&worker_run)) {
        GstSample *sample = gst_app_sink_try_pull_sample(GST_APP_SINK(appsink), 200 * GST_MSECOND);
        if (sample == NULL) {
            GstMessage *msg = gst_bus_pop_filtered(bus, GST_MESSAGE_ERROR | GST_MESSAGE_WARNING);
            if (msg != NULL) {
                GError *gerr = NULL;
                gchar *dbg = NULL;
                if (GST_MESSAGE_TYPE(msg) == GST_MESSAGE_ERROR)
                    gst_message_parse_error(msg, &gerr, &dbg);
                else
                    gst_message_parse_warning(msg, &gerr, &dbg);
                fprintf(stderr, "Camera pipeline: %s\n", gerr ? gerr->message : "unknown");
                if (gerr != NULL)
                    g_error_free(gerr);
                g_free(dbg);
                gst_message_unref(msg);
            }
            if (++misses % 10 == 0)
                fprintf(stderr, "No camera frames received yet\n");
            continue;
        }
        misses = 0;

        GstBuffer *buffer = gst_sample_get_buffer(sample);
        GstCaps *caps = gst_sample_get_caps(sample);
        int width = 0, height = 0;
        if (caps != NULL) {
            GstStructure *st = gst_caps_get_structure(caps, 0);
            gst_structure_get_int(st, "width", &width);
            gst_structure_get_int(st, "height", &height);
        }

        GstMapInfo map;
        if (buffer != NULL && width > 0 && height > 0 && gst_buffer_map(buffer, &map, GST_MAP_READ)) {
            int stride = (int)(map.size / (gsize)height);
            if (stride >= width * 4) {
                double red_pct, green_pct;
                analyze(map.data, width, height, stride, &red_pct, &green_pct);

                color_t confirmed = confirm_color(classify_frame(red_pct, green_pct));
                if (confirmed != COLOR_NONE) {
                    robot_state_t state;
                    target_gen_get(&state);
                    process_color(confirmed, &state);
                    target_gen_set(&state);
                }

                pthread_mutex_lock(&result_lock);
                latest.red_percent = red_pct;
                latest.green_percent = green_pct;
                latest.detected = confirmed;
                pthread_mutex_unlock(&result_lock);

                char text[96];
                snprintf(text, sizeof(text), "%s  R %.1f%%  G %.1f%%",
                         color_name(confirmed), red_pct, green_pct);
                g_object_set(overlay, "text", text, NULL);

                if (++frame_count % 30 == 0) {
                    printf("frame %ld  %dx%d stride %d  R %.2f%%  G %.2f%%\n",
                           frame_count, width, height, stride, red_pct, green_pct);
                    fflush(stdout);
                }
            } else {
                fprintf(stderr, "Unexpected frame layout: %dx%d, %zu bytes\n",
                        width, height, (size_t)map.size);
            }
            gst_buffer_unmap(buffer, &map);
        }
        gst_sample_unref(sample);
    }
    gst_object_unref(bus);
    return NULL;
}

int vision_start(void)
{
    const char *sink = getenv("VISION_SINK");
    if (sink == NULL)
        sink = "autovideosink";

    const char *sensor_env = getenv("VISION_SENSOR");
    int sensor = sensor_env != NULL ? atoi(sensor_env) : 0;

    char desc[1024];
    snprintf(desc, sizeof(desc),
        "nvarguscamerasrc sensor-id=%d ! "
        "video/x-raw(memory:NVMM),width=1280,height=720,framerate=30/1 ! "
        "nvvidconv ! video/x-raw,format=BGRx,width=%d,height=%d ! tee name=t "
        "t. ! queue max-size-buffers=2 leaky=downstream ! "
        "textoverlay name=overlay font-desc=\"Sans Bold 24\" valignment=top halignment=left ! "
        "videoconvert ! %s sync=false "
        "t. ! queue max-size-buffers=1 leaky=downstream ! "
        "appsink name=sink max-buffers=1 drop=true sync=false caps=video/x-raw,format=BGRx",
        sensor, FRAME_W, FRAME_H, sink);

    gst_init(NULL, NULL);

    GError *err = NULL;
    pipeline = gst_parse_launch(desc, &err);
    if (pipeline == NULL) {
        fprintf(stderr, "Pipeline error: %s\n", err ? err->message : "unknown");
        if (err != NULL)
            g_error_free(err);
        return -1;
    }
    if (err != NULL)
        g_error_free(err);

    appsink = gst_bin_get_by_name(GST_BIN(pipeline), "sink");
    overlay = gst_bin_get_by_name(GST_BIN(pipeline), "overlay");
    if (appsink == NULL || overlay == NULL) {
        fprintf(stderr, "Pipeline elements missing\n");
        gst_object_unref(pipeline);
        return -1;
    }

    if (gst_element_set_state(pipeline, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
        fprintf(stderr, "Cannot start camera pipeline\n");
        gst_object_unref(appsink);
        gst_object_unref(overlay);
        gst_object_unref(pipeline);
        return -1;
    }

    atomic_store(&worker_run, true);
    if (pthread_create(&worker, NULL, vision_worker, NULL) != 0) {
        fprintf(stderr, "Cannot start vision thread\n");
        vision_stop();
        return -1;
    }
    return 0;
}

void vision_stop(void)
{
    if (atomic_exchange(&worker_run, false))
        pthread_join(worker, NULL);
    gst_element_set_state(pipeline, GST_STATE_NULL);
    gst_object_unref(appsink);
    gst_object_unref(overlay);
    gst_object_unref(pipeline);
}

void vision_get(vision_result_t *out)
{
    pthread_mutex_lock(&result_lock);
    *out = latest;
    pthread_mutex_unlock(&result_lock);
}