#include "service.h"
#include "hyperion_client.h"
#include "json_rpc_client.h"
#include "log.h"
#include "pthread.h"
#include "settings.h"
#include "unicapture.h"
#include "utils.h"
#include "version.h"
#include <errno.h>
#include <luna-service2/lunaservice.h>
#include <stdio.h>
#include <sys/stat.h>
#include <unistd.h>

// This is a deprecated symbol present in meta-lg-webos-ndk but missing in
// latest buildroot NDK. It is required for proper public service registration
// before webOS 3.5.
//
// SECURITY_COMPATIBILITY flag present in CMakeList disables deprecation notices, see:
// https://github.com/webosose/luna-service2/blob/b74b1859372597fcd6f0f7d9dc3f300acbf6ed6c/include/public/luna-service2/lunaservice.h#L49-L53
extern bool LSRegisterPubPriv(const char* name, LSHandle** sh,
    bool public_bus,
    LSError* lserror) __attribute__((weak));

static void service_on_histogram_fallback(void* data, bool active);

void* connection_loop(void* data)
{
    service_t* service = (service_t*)data;
    DBG("Starting connection loop");
    while (service->connection_loop_running) {
        INFO("Connecting hyperion-client..");
        if ((hyperion_client("webos", service->settings->address, service->settings->port,
                service->settings->unix_socket, service->settings->priority))
            != 0) {
            ERR("Error! hyperion_client.");
        } else {
            INFO("hyperion-client connected!");
            service->connected = true;
            service_on_histogram_fallback(service, service->unicapture.fallback_video_running);
            while (service->connection_loop_running) {
                if (hyperion_read() < 0) {
                    ERR("Error! Connection timeout.");
                    break;
                }
            }
            service->connected = false;
        }

        hyperion_destroy();

        if (service->connection_loop_running) {
            INFO("Connection destroyed, waiting...");
            sleep(1);
        }
    }

    INFO("Ending connection loop");
    DBG("Connection loop exiting");
    return 0;
}

int service_feed_frame(void* data __attribute__((unused)), int width, int height, uint8_t* rgb_data)
{
    int ret;
    if ((ret = hyperion_set_image(rgb_data, width, height)) != 0) {
        WARN("Frame sending failed: %d", ret);
    }

    return 0;
}

static pthread_mutex_t hdr_state_lock = PTHREAD_MUTEX_INITIALIZER;
static int last_histogram_fallback_state = -1;
static bool hyperhdr_hdr_supported = true;

static void service_on_histogram_fallback(void* data, bool active)
{
    service_t* service = (service_t*)data;
    if (service == NULL || service->settings == NULL || service->settings->no_hdr)
        return;

    pthread_mutex_lock(&hdr_state_lock);
    if (!hyperhdr_hdr_supported) {
        pthread_mutex_unlock(&hdr_state_lock);
        return;
    }

    int new_state = active ? 1 : 0;
    if (!active && last_histogram_fallback_state == 0) {
        pthread_mutex_unlock(&hdr_state_lock);
        return;
    }

    if (!service->connected || service->power_paused) {
        last_histogram_fallback_state = -1;
        pthread_mutex_unlock(&hdr_state_lock);
        return;
    }

    char* host = service->settings->unix_socket ? "127.0.0.1" : service->settings->address;
    DynamicRange range = service->last_tv_range;
    pthread_mutex_unlock(&hdr_state_lock);

    INFO("Histogram fallback %s: setting HyperHDR tone mapping to %s", active ? "active" : "ended", active ? "OFF (0)" : "ON (1)");
    int hdr_ret = set_hdr_state(host, RPC_PORT, range, active);

    pthread_mutex_lock(&hdr_state_lock);
    if (hdr_ret == 1) {
        hyperhdr_hdr_supported = false;
        last_histogram_fallback_state = new_state;
    } else if (hdr_ret != 0) {
        WARN("service_on_histogram_fallback: set_hdr_state failed (will retry)");
        last_histogram_fallback_state = -1;
    } else {
        last_histogram_fallback_state = new_state;
    }
    pthread_mutex_unlock(&hdr_state_lock);
}

int service_feed_nv12_frame(void* data __attribute__((unused)), int width, int height, uint8_t* y, uint8_t* uv, int stride_y, int stride_uv)
{
    int ret;
    if ((ret = hyperion_set_nv12_image(y, uv, width, height, stride_y, stride_uv)) != 0) {
        WARN("Frame sending failed: %d", ret);
    }

    return 0;
}

int service_init(service_t* service, settings_t* settings)
{
    service->settings = settings;

    // Also called when settings change; the TV only tells the rate when it changes.
    const double source_fps = service->unicapture.source_fps;
    unicapture_init(&service->unicapture);
    service->unicapture.source_fps = source_fps;
    service->unicapture.vsync = settings->vsync;
    service->unicapture.fps = settings->fps;
    service->unicapture.target_format = settings->send_nv12 ? PIXFMT_YUV420_SEMI_PLANAR : PIXFMT_RGB;
    service->unicapture.callback = &service_feed_frame;
    service->unicapture.callback_nv12 = &service_feed_nv12_frame;
    service->unicapture.fallback_callback = &service_on_histogram_fallback;
    service->last_tv_range = (DynamicRange)0;
    last_histogram_fallback_state = -1;
    hyperhdr_hdr_supported = true;
    service->unicapture.callback_data = (void*)service;
    service->unicapture.dump_frames = settings->dump_frames;

    service_init_backends(service);

    return 0;
}

static capture_backend_t fallback_video_backend;
static bool fallback_backend_initialized = false;

void service_init_backends(service_t* service)
{
    settings_t* settings = service->settings;

    cap_backend_config_t config;
    config.resolution_width = settings->width;
    config.resolution_height = settings->height;
    config.fps = settings->fps;
    config.quirks = settings->quirks;

    const char* const ui_backends[] = { "libgm_backend.so", "libhalgal_backend.so", NULL };
    service->unicapture.video_config = config;
    const char* const video_backends[] = { "libvtcapture_backend.so", "libdile_vt_backend.so", NULL };
    char backend_name[FILENAME_MAX] = { 0 };

    if (!service->ui_backend_initialized) {
        service->unicapture.ui_capture = NULL;

        if (settings->no_gui) {
            INFO("UI capture disabled");
        } else {
            if (settings->ui_backend == NULL || settings->ui_backend[0] == '\0' || strcmp(settings->ui_backend, "auto") == 0) {
                INFO("Autodetecting UI backend...");
                if (unicapture_try_backends(&config, &service->ui_backend, ui_backends) == 0) {
                    service->unicapture.ui_capture = &service->ui_backend;
                    service->ui_backend_initialized = true;
                }
            } else {
                snprintf(backend_name, sizeof(backend_name), "%s_backend.so", settings->ui_backend);
                if (unicapture_init_backend(&config, &service->ui_backend, backend_name) == 0) {
                    service->unicapture.ui_capture = &service->ui_backend;
                    service->ui_backend_initialized = true;
                }
            }
        }
    }

    if (settings->histogram_profile != NULL && strlen(settings->histogram_profile) > 0) {
        setenv("HYPERION_HISTOGRAM_PROFILE", settings->histogram_profile, 1);
    }
    if (settings->histogram_geometry != NULL && strlen(settings->histogram_geometry) > 0) {
        setenv("HYPERION_HISTOGRAM_GEOMETRY", settings->histogram_geometry, 1);
    }

    if (!service->video_backend_initialized) {
        service->unicapture.video_capture = NULL;

        if (settings->no_video) {
            INFO("Video capture disabled");
        } else {
            if (settings->video_backend == NULL || settings->video_backend[0] == '\0' || strcmp(settings->video_backend, "auto") == 0) {
                INFO("Autodetecting video backend...");
                if (unicapture_try_backends(&config, &service->video_backend, video_backends) == 0) {
                    service->unicapture.video_capture = &service->video_backend;
                    service->video_backend_initialized = true;
                }
            } else {
                snprintf(backend_name, sizeof(backend_name), "%s_backend.so", settings->video_backend);
                if (unicapture_init_backend(&config, &service->video_backend, backend_name) == 0) {
                    service->unicapture.video_capture = &service->video_backend;
                    service->video_backend_initialized = true;
                }
            }

            if (settings->histogram_fallback) {
                if (!fallback_backend_initialized && service->video_backend.name != NULL && strcmp(service->video_backend.name, "libvtcapture_backend.so") == 0) {
                    if (unicapture_init_backend(&config, &fallback_video_backend, "libhistogram_backend.so") == 0) {
                        INFO("Histogram fallback backend ready (profile: %s).",
                            settings->histogram_profile ? settings->histogram_profile : "default");
                        service->unicapture.fallback_video_capture = &fallback_video_backend;
                        fallback_backend_initialized = true;
                    } else {
                        WARN("Histogram fallback backend could not be initialized.");
                    }
                } else if (fallback_backend_initialized) {
                    service->unicapture.fallback_video_capture = &fallback_video_backend;
                }
            } else {
                INFO("Histogram fallback disabled by configuration.");
            }
        }
    }
}

void service_destroy_backends(service_t* service)
{
    if (service->ui_backend_initialized && service->ui_backend.cleanup) {
        DBG("Cleaning up UI backend...");
        DBG("Result: %d", service->ui_backend.cleanup(service->ui_backend.state));
        service->ui_backend_initialized = false;
    }

    if (service->video_backend_initialized && service->video_backend.cleanup && service->video_backend.state != NULL) {
        DBG("Cleaning up video backend...");
        DBG("Result: %d", service->video_backend.cleanup(service->video_backend.state));
        service->video_backend_initialized = false;
    }

    if (service->unicapture.fallback_video_capture != NULL && service->unicapture.fallback_video_capture->cleanup) {
        DBG("Cleaning up Histogram fallback backend...");
        service->unicapture.fallback_video_capture->cleanup(service->unicapture.fallback_video_capture->state);
        free(service->unicapture.fallback_video_capture->name);
        memset(service->unicapture.fallback_video_capture, 0, sizeof(capture_backend_t));
        service->unicapture.fallback_video_capture = NULL;
        fallback_backend_initialized = false;
    }
}

int service_destroy(service_t* service)
{
    service_stop(service);
    return 0;
}

int service_start(service_t* service)
{
    if (service->running) {
        return 1;
    }

    service_init_backends(service);

    service->running = true;
    int res = unicapture_start(&service->unicapture);

    if (res != 0) {
        service->running = false;
        return res;
    }

    service->connection_loop_running = true;
    if (pthread_create(&service->connection_thread, NULL, connection_loop, service) != 0) {
        unicapture_stop(&service->unicapture);
        service->connection_loop_running = false;
        service->running = false;
        return -1;
    }
    return 0;
}

int service_stop(service_t* service)
{
    if (!service->running) {
        return 1;
    }

    service->connection_loop_running = false;
    unicapture_stop(&service->unicapture);
    pthread_join(service->connection_thread, NULL);
    service->running = false;

    service_destroy_backends(service);

    return 0;
}

bool service_method_start(LSHandle* sh, LSMessage* msg, void* data)
{
    service_t* service = (service_t*)data;
    LSError lserror;
    LSErrorInit(&lserror);

    jvalue_ref jobj = jobject_create();

    jobject_set(jobj, j_cstr_to_buffer("returnValue"), jboolean_create(service_start(service) == 0));

    LSMessageReply(sh, msg, jvalue_tostring_simple(jobj), &lserror);

    j_release(&jobj);
    return false;
}

bool service_method_stop(LSHandle* sh, LSMessage* msg, void* data)
{
    service_t* service = (service_t*)data;
    LSError lserror;
    LSErrorInit(&lserror);

    jvalue_ref jobj = jobject_create();

    jobject_set(jobj, j_cstr_to_buffer("returnValue"), jboolean_create(service_stop(service) == 0));

    LSMessageReply(sh, msg, jvalue_tostring_simple(jobj), &lserror);

    j_release(&jobj);
    return false;
}

bool service_method_status(LSHandle* sh, LSMessage* msg, void* data)
{
    service_t* service = (service_t*)data;
    jvalue_ref jobj = jobject_create();
    LSError lserror;
    LSErrorInit(&lserror);

    jobject_set(jobj, j_cstr_to_buffer("returnValue"), jboolean_create(true));
    jobject_set(jobj, j_cstr_to_buffer("elevated"), jboolean_create(getuid() == 0));
    jobject_set(jobj, j_cstr_to_buffer("version"), jstring_create(HYPERION_WEBOS_VERSION));
    jobject_set(jobj, j_cstr_to_buffer("isRunning"), jboolean_create(service->running));
    jobject_set(jobj, j_cstr_to_buffer("connected"), jboolean_create(service->connected));
    bool fallback_active = service->unicapture.fallback_video_running && service->unicapture.fallback_video_capture && service->unicapture.fallback_video_capture->name;
    const char* active_video_name = fallback_active ? service->unicapture.fallback_video_capture->name : service->video_backend.name;
    bool any_video_running = service->unicapture.video_capture_running || service->unicapture.fallback_video_running;
    jobject_set(jobj, j_cstr_to_buffer("videoBackend"), active_video_name ? jstring_create(active_video_name) : jnull());
    jobject_set(jobj, j_cstr_to_buffer("videoRunning"), jboolean_create(any_video_running));
    jobject_set(jobj, j_cstr_to_buffer("uiBackend"), service->ui_backend.name ? jstring_create(service->ui_backend.name) : jnull());
    jobject_set(jobj, j_cstr_to_buffer("uiRunning"), jboolean_create(service->unicapture.ui_capture_running));
    jobject_set(jobj, j_cstr_to_buffer("framerate"), jnumber_create_f64(service->unicapture.metrics.framerate));

    LSMessageReply(sh, msg, jvalue_tostring_simple(jobj), &lserror);

    j_release(&jobj);

    return true;
}

bool service_method_get_settings(LSHandle* sh, LSMessage* msg, void* data)
{
    service_t* service = (service_t*)data;
    LSError lserror;
    LSErrorInit(&lserror);

    jvalue_ref jobj = jobject_create();

    jobject_set(jobj, j_cstr_to_buffer("returnValue"), jboolean_create(true));
    settings_save_json(service->settings, jobj);

    LSMessageReply(sh, msg, jvalue_tostring_simple(jobj), &lserror);

    j_release(&jobj);

    return true;
}

bool service_method_set_settings(LSHandle* sh, LSMessage* msg, void* data)
{
    service_t* service = (service_t*)data;
    LSError lserror;
    LSErrorInit(&lserror);

    JSchemaInfo schema;
    jvalue_ref parsed;

    jschema_info_init(&schema, jschema_all(), NULL, NULL);
    parsed = jdom_parse(j_cstr_to_buffer(LSMessageGetPayload(msg)), DOMOPT_NOOPT, &schema);

    if (jis_null(parsed)) {
        j_release(&parsed);
        return false;
    }

    int res = settings_load_json(service->settings, parsed);
    if (res == 0) {
        if (settings_save_file(service->settings, SETTINGS_PERSISTENCE_PATH) != 0) {
            WARN("Settings save failed");
        }

        const char* startup_directory = "/var/lib/webosbrew/init.d";
        const char* startup_symlink = "/var/lib/webosbrew/init.d/piccapautostart";
        const char* startup_script = "/media/developer/apps/usr/palm/services/org.webosbrew.piccap.service/piccapautostart";

        if (unlink(startup_symlink) != 0 && errno != ENOENT) {
            WARN("Startup symlink removal failed: %s", strerror(errno));
        }

        if (service->settings->autostart) {
            mkdir(startup_directory, 0755);
            if (symlink(startup_script, startup_symlink) != 0) {
                WARN("Startup symlink creation failed: %s", strerror(errno));
            }
        }
    }

    bool destroyed = service_destroy(service) == 0;

    service_init(service, service->settings);

    if (destroyed) {
        service_start(service);
    }

    jvalue_ref jobj = jobject_create();
    jobject_set(jobj, j_cstr_to_buffer("returnValue"), jboolean_create(res == 0));

    LSMessageReply(sh, msg, jvalue_tostring_simple(jobj), &lserror);

    j_release(&parsed);
    j_release(&jobj);

    return true;
}

LSMethod methods[] = {
    { "start", service_method_start, LUNA_METHOD_FLAGS_NONE },
    { "stop", service_method_stop, LUNA_METHOD_FLAGS_NONE },
    { "status", service_method_status, LUNA_METHOD_FLAGS_NONE },
    { "getSettings", service_method_get_settings, LUNA_METHOD_FLAGS_NONE },
    { "setSettings", service_method_set_settings, LUNA_METHOD_FLAGS_NONE },
    { 0, 0, 0 }
};

static bool power_callback(LSHandle* sh __attribute__((unused)), LSMessage* msg, void* data)
{
    JSchemaInfo schema;
    jvalue_ref parsed;
    service_t* service = (service_t*)data;

    if (service->settings->no_powerstate) {
        return false;
    }

    INFO("Power status callback message: %s", LSMessageGetPayload(msg));

    jschema_info_init(&schema, jschema_all(), NULL, NULL);
    parsed = jdom_parse(j_cstr_to_buffer(LSMessageGetPayload(msg)), DOMOPT_NOOPT, &schema);

    // Parsing failed
    if (jis_null(parsed)) {
        j_release(&parsed);
        return true;
    }

    jvalue_ref state_ref = jobject_get(parsed, j_cstr_to_buffer("state"));
    if (!jis_valid(state_ref)) {
        DBG("power_callback: luna-reply does not contain 'state'");
        j_release(&parsed);
        return true;
    }

    raw_buffer state_buf = jstring_get(state_ref);
    const char* state_str = state_buf.m_str;
    bool target_state = strcmp(state_str, "Active") == 0;

    const bool pf = !target_state;
    __atomic_store(&service->unicapture.power_paused, &pf, __ATOMIC_RELAXED);
    if (!service->running && target_state && service->power_paused) {
        INFO("Resuming after power pause...");
        service->power_paused = false;
        service_start(service);
    }

    if (service->running && !target_state && !service->power_paused) {
        INFO("Pausing due to power event...");
        service->power_paused = true;
        service_stop(service);
    }

    jstring_free_buffer(state_buf);
    j_release(&parsed);

    return true;
}

static bool videooutput_callback(LSHandle* sh __attribute__((unused)), LSMessage* msg, void* data)
{
    JSchemaInfo schema;
    jvalue_ref parsed;
    service_t* service = (service_t*)data;

    // INFO("Videooutput status callback message: %s", LSMessageGetPayload(msg));

    jschema_info_init(&schema, jschema_all(), NULL, NULL);
    parsed = jdom_parse(j_cstr_to_buffer(LSMessageGetPayload(msg)), DOMOPT_NOOPT, &schema);

    // Parsing failed
    if (jis_null(parsed)) {
        j_release(&parsed);
        return false; // was true; why?
    }

    // Get to the information we want (hdrType)
    jvalue_ref video_ref = jobject_get(parsed, j_cstr_to_buffer("video"));
    if (jis_null(video_ref) || !jis_valid(video_ref)) {
        j_release(&parsed);
        return false;
    }
    if (jis_array(video_ref) && jarray_size(video_ref) == 0) {
        // No video: the last rate says nothing about the next one.
        const double no_fps = 0;
        const bool no_video = false;
        __atomic_store(&service->unicapture.source_fps, &no_fps, __ATOMIC_RELAXED);
        __atomic_store(&service->unicapture.video_active, &no_video, __ATOMIC_RELAXED);
        j_release(&parsed);
        return false;
    }
    const bool has_video = true;
    __atomic_store(&service->unicapture.video_active, &has_video, __ATOMIC_RELAXED);
    jvalue_ref video_0_ref = jarray_get(video_ref, 0); // should always be index 0 = main screen ?!
    if (jis_null(video_0_ref) || !jis_valid(video_0_ref)) {
        j_release(&parsed);
        return false;
    }
    double source_fps = 0;
    jvalue_ref frame_rate_ref = jobject_get(video_0_ref, j_cstr_to_buffer("frameRate"));
    if (jis_number(frame_rate_ref)) {
        jnumber_get_f64(frame_rate_ref, &source_fps);
    }
    __atomic_store(&service->unicapture.source_fps, &source_fps, __ATOMIC_RELAXED);

    if (service->settings->no_hdr) {
        j_release(&parsed);
        return false;
    }

    jvalue_ref video_info_ref = jobject_get(video_0_ref, j_cstr_to_buffer("videoInfo"));
    if (jis_null(video_info_ref) || !jis_valid(video_info_ref)) {
        j_release(&parsed);
        return false;
    }
    jvalue_ref hdr_type_ref = jobject_get(video_info_ref, j_cstr_to_buffer("hdrType"));
    if (jis_null(hdr_type_ref) || !jis_valid(hdr_type_ref) || !jis_string(hdr_type_ref)) {
        j_release(&parsed);
        return false;
    }

    raw_buffer hdr_type_buf = jstring_get(hdr_type_ref);
    const char* hdr_type_str = hdr_type_buf.m_str;
    INFO("videooutput_callback: hdrType: %s", hdr_type_str);
    DynamicRange range = get_dynamic_range(hdr_type_str);
    if (service->last_tv_range != range) {
        uint64_t u = getticks_us();
        __atomic_store(&service->unicapture.source_changed_us, &u, __ATOMIC_RELAXED);
    }
    service->last_tv_range = range;
    pthread_mutex_lock(&hdr_state_lock);
    if (hyperhdr_hdr_supported && !service->power_paused && !service->unicapture.fallback_video_running) {
        last_histogram_fallback_state = 0;
        pthread_mutex_unlock(&hdr_state_lock);
        int ret = set_hdr_state(service->settings->unix_socket ? "127.0.0.1" : service->settings->address, RPC_PORT, range, false);
        pthread_mutex_lock(&hdr_state_lock);
        if (ret == 1) {
            hyperhdr_hdr_supported = false;
        } else if (ret != 0) {
            ERR("videooutput_callback: set_hdr_state failed, ret: %d", ret);
        }
    }
    pthread_mutex_unlock(&hdr_state_lock);

    jstring_free_buffer(hdr_type_buf);
    j_release(&parsed);

    return true;
}

static bool picture_callback(LSHandle* sh __attribute__((unused)), LSMessage* msg, void* data)
{
    JSchemaInfo schema;
    jvalue_ref parsed;
    service_t* service = (service_t*)data;

    if (service->settings->no_hdr) {
        return false;
    }

    // INFO("getSystemSettings/picture status callback message: %s", LSMessageGetPayload(msg));

    jschema_info_init(&schema, jschema_all(), NULL, NULL);
    parsed = jdom_parse(j_cstr_to_buffer(LSMessageGetPayload(msg)), DOMOPT_NOOPT, &schema);

    // Parsing failed
    if (jis_null(parsed)) {
        j_release(&parsed);
        return false; // was true; why?
    }

    // Get to the information we want (dynamicRange)
    jvalue_ref dimension_ref = jobject_get(parsed, j_cstr_to_buffer("dimension"));
    if (jis_null(dimension_ref) || !jis_valid(dimension_ref)) {
        j_release(&parsed);
        return false;
    }
    jvalue_ref dynamic_range_ref = jobject_get(dimension_ref, j_cstr_to_buffer("dynamicRange"));
    if (jis_null(dynamic_range_ref) || !jis_valid(dynamic_range_ref) || !jis_string(dynamic_range_ref)) {
        j_release(&parsed);
        return false;
    }

    raw_buffer dynamic_range_buf = jstring_get(dynamic_range_ref);
    const char* dynamic_range_str = dynamic_range_buf.m_str;
    INFO("picture_callback: dynamicRange: %s", dynamic_range_str);

    DynamicRange range = get_dynamic_range(dynamic_range_str);
    if (service->last_tv_range != range) {
        uint64_t u = getticks_us();
        __atomic_store(&service->unicapture.source_changed_us, &u, __ATOMIC_RELAXED);
    }
    service->last_tv_range = range;
    pthread_mutex_lock(&hdr_state_lock);
    if (hyperhdr_hdr_supported && !service->power_paused && !service->unicapture.fallback_video_running) {
        last_histogram_fallback_state = 0;
        pthread_mutex_unlock(&hdr_state_lock);
        int ret = set_hdr_state(service->settings->unix_socket ? "127.0.0.1" : service->settings->address, RPC_PORT, range, false);
        pthread_mutex_lock(&hdr_state_lock);
        if (ret == 1) {
            hyperhdr_hdr_supported = false;
        } else if (ret != 0) {
            ERR("videooutput_callback: set_hdr_state failed, ret: %d", ret);
        }
    }
    pthread_mutex_unlock(&hdr_state_lock);

    jstring_free_buffer(dynamic_range_buf);
    j_release(&parsed);

    return true;
}

int service_register(service_t* service, GMainLoop* loop)
{
    LSHandle* handle = NULL;
    LSHandle* handlelegacy = NULL;
    LSError lserror;

    LSErrorInit(&lserror);

    DBG("Try register with LSRegister");
    bool registered = LSRegister(SERVICE_NAME, &handle, &lserror);

    bool registeredLegacy = false;

    if (&LSRegisterPubPriv != NULL) {
        DBG("Try legacy register with LSRegisterPubPriv");
        registeredLegacy = LSRegisterPubPriv(SERVICE_NAME, &handlelegacy, true, &lserror);
    }

    if (!registered && !registeredLegacy) {
        ERR("Unable to register on Luna bus: %s", lserror.message);
        LSErrorFree(&lserror);
        return -1;
    }

    LSRegisterCategory(handle, "/", methods, NULL, NULL, &lserror);
    LSCategorySetData(handle, "/", service, &lserror);

    LSGmainAttach(handle, loop, &lserror);

    if (!LSCall(handle, "luna://com.webos.service.tvpower/power/getPowerState", "{\"subscribe\":true}", power_callback, (void*)service, NULL, &lserror)) {
        WARN("Power state monitoring call failed: %s", lserror.message);
    }

    if (!LSCall(handle, "luna://com.webos.service.videooutput/getStatus", "{\"subscribe\":true}", videooutput_callback, (void*)service, NULL, &lserror)) {
        WARN("videooutput/getStatus call failed: %s", lserror.message);
    }

    if (!LSCall(handle, "luna://com.webos.settingsservice/getSystemSettings", "{\"category\":\"picture\",\"subscribe\":true}", picture_callback, (void*)service, NULL, &lserror)) {
        WARN("settingsservice/getSystemSettings call failed: %s", lserror.message);
    }

    if (registeredLegacy) {
        LSRegisterCategory(handlelegacy, "/", methods, NULL, NULL, &lserror);
        LSCategorySetData(handlelegacy, "/", service, &lserror);
        LSGmainAttach(handlelegacy, loop, &lserror);

        if (!LSCall(handlelegacy, "luna://com.webos.service.tvpower/power/getPowerState", "{\"subscribe\":true}", power_callback, (void*)service, NULL, &lserror)) {
            WARN("Power state monitoring call failed: %s", lserror.message);
        }

        if (!LSCall(handlelegacy, "luna://com.webos.service.videooutput/getStatus", "{\"subscribe\":true}", videooutput_callback, (void*)service, NULL, &lserror)) {
            WARN("videooutput/getStatus call failed: %s", lserror.message);
        }

        if (!LSCall(handlelegacy, "luna://com.webos.settingsservice/getSystemSettings", "{\"category\":\"picture\",\"subscribe\":true}", picture_callback, (void*)service, NULL, &lserror)) {
            WARN("settingsservice/getSystemSettings call failed: %s", lserror.message);
        }
    }

    LSErrorFree(&lserror);
    return 0;
}
