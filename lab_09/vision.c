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

static void analyze(const guint8 *data, double *red_pct, double *green_pct)
{
    long red_count = 0;
    long green_count = 0;
    long total = 0;

    for (int y = 0; y < FRAME_H; y += PIXEL_STEP) {
        const guint8 *row = data + (size_t)y * FRAME_W * 4;
        for (int x = 0; x < FRAME_W; x += PIXEL_STEP) {
            int b = row[x * 4];
            int g = row[x * 4 + 1];
            int r = row[x * 4 + 2];

            if (r > 150 && r > (1.5 * g) && r > (1.5 * b))
                red_count++;
            if (g > 150 && g > (1.5 * r) && g > (1.5 * b))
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

    while (atomic_load(&worker_run)) {
        GstSample *sample = gst_app_sink_try_pull_sample(GST_APP_SINK(appsink), 200 * GST_MSECOND);
        if (sample == NULL)
            continue;

        GstBuffer *buffer = gst_sample_get_buffer(sample);
        GstMapInfo map;
        if (buffer != NULL && gst_buffer_map(buffer, &map, GST_MAP_READ)) {
            if (map.size >= (gsize)FRAME_W * FRAME_H * 4) {
                double red_pct, green_pct;
                analyze(map.data, &red_pct, &green_pct);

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
            }
            gst_buffer_unmap(buffer, &map);
        }
        gst_sample_unref(sample);
    }
    return NULL;
}

int vision_start(void)
{
    const char *sink = getenv("VISION_SINK");
    if (sink == NULL)
        sink = "autovideosink";

    char desc[1024];
    snprintf(desc, sizeof(desc),
        "nvarguscamerasrc sensor-id=0 ! "
        "video/x-raw(memory:NVMM),width=1280,height=720,framerate=30/1 ! "
        "nvvidconv ! video/x-raw,format=BGRx,width=%d,height=%d ! tee name=t "
        "t. ! queue max-size-buffers=2 leaky=downstream ! "
        "textoverlay name=overlay font-desc=\"Sans Bold 24\" valignment=top halignment=left ! "
        "videoconvert ! %s sync=false "
        "t. ! queue max-size-buffers=1 leaky=downstream ! "
        "appsink name=sink max-buffers=1 drop=true sync=false caps=video/x-raw,format=BGRx",
        FRAME_W, FRAME_H, sink);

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
