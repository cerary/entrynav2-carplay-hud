/*
 * apnl6_shim.c - Read-only LD_PRELOAD observer for EntryNav2 Asia nav (apnl6).
 *
 * Passes every vmostConnect() and vmostMostMsgSend() call through untouched.
 * Learns apnl6's top-level HUD Frame InstanceIDs (CCreateInstance type == 0x01:
 * TopFrame, TopFrame2 speed-camera alerts, TopFrame3 junction views) from
 * outgoing 0x0200 + incoming 0x0200 ResultAck, and emits a tiny non-blocking
 * Unix datagram to /tmp/hud_oem_obs.sock ONLY for those top-level Frames
 * (ignoring child TextArea/Image widgets whose visibility stays 1 when their
 * parent TopFrame hides).
 *
 * No files are opened or written on the head unit. No threads are spawned.
 */

#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include "hud_oem_obs.h"
#include "vmost_api.h"

#define HUD_LOG_INGEST_SOCK_PATH "/tmp/hud_log_ingest.sock"
#define MAX_TRACKED_FRAMES       32

typedef int (*vmost_send_fn)(VMost_Msg_t *msg);
typedef int (*vmost_connect_fn)(VMost_MsgReceivedCb msg_cb, void *user_data, uint8_t use_glib_mainloop);

static volatile int g_is_apnl6 = 0;
static volatile int g_init_done = 0;
static vmost_send_fn g_real_send = NULL;
static vmost_connect_fn g_real_connect = NULL;
static VMost_MsgReceivedCb g_real_msg_cb = NULL;
static void *g_real_user_data = NULL;
static int g_obs_fd = -1;
static struct sockaddr_un g_obs_addr;
static struct sockaddr_un g_log_addr;
static volatile int g_banner_sent = 0;

static pthread_mutex_t g_track_mu = PTHREAD_MUTEX_INITIALIZER;
static uint16_t g_frame_handles[MAX_TRACKED_FRAMES];
static int g_frame_handle_count = 0;
static uint16_t g_frame_insts[MAX_TRACKED_FRAMES];
static int g_frame_inst_count = 0;

static void send_dgram(const struct sockaddr_un *dst, const void *buf, size_t len) {
    if (g_obs_fd < 0 || !dst || !buf || len == 0) return;
    (void)sendto(g_obs_fd, buf, len, MSG_DONTWAIT | MSG_NOSIGNAL,
                 (const struct sockaddr *)dst, sizeof(*dst));
}

static void shim_log_line(const char *line) {
    if (!line || !line[0]) return;
    send_dgram(&g_log_addr, line, strlen(line));
}

static uint16_t rd_be16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static void track_add_handle(uint16_t handle) {
    pthread_mutex_lock(&g_track_mu);
    for (int i = 0; i < g_frame_handle_count; i++) {
        if (g_frame_handles[i] == handle) {
            pthread_mutex_unlock(&g_track_mu);
            return;
        }
    }
    if (g_frame_handle_count < MAX_TRACKED_FRAMES) {
        g_frame_handles[g_frame_handle_count++] = handle;
    }
    pthread_mutex_unlock(&g_track_mu);
}

static int track_has_handle(uint16_t handle) {
    int found = 0;
    pthread_mutex_lock(&g_track_mu);
    for (int i = 0; i < g_frame_handle_count; i++) {
        if (g_frame_handles[i] == handle) { found = 1; break; }
    }
    pthread_mutex_unlock(&g_track_mu);
    return found;
}

static void track_add_inst(uint16_t inst) {
    if (inst == 0) return;
    pthread_mutex_lock(&g_track_mu);
    for (int i = 0; i < g_frame_inst_count; i++) {
        if (g_frame_insts[i] == inst) {
            pthread_mutex_unlock(&g_track_mu);
            return;
        }
    }
    if (g_frame_inst_count < MAX_TRACKED_FRAMES) {
        g_frame_insts[g_frame_inst_count++] = inst;
    }
    pthread_mutex_unlock(&g_track_mu);
}

static void track_remove_inst(uint16_t inst) {
    pthread_mutex_lock(&g_track_mu);
    for (int i = 0; i < g_frame_inst_count; i++) {
        if (g_frame_insts[i] == inst) {
            g_frame_insts[i] = g_frame_insts[g_frame_inst_count - 1];
            g_frame_inst_count--;
            break;
        }
    }
    pthread_mutex_unlock(&g_track_mu);
}

static int track_is_frame_inst(uint16_t inst) {
    int found = 0;
    pthread_mutex_lock(&g_track_mu);
    for (int i = 0; i < g_frame_inst_count; i++) {
        if (g_frame_insts[i] == inst) { found = 1; break; }
    }
    pthread_mutex_unlock(&g_track_mu);
    return found;
}

__attribute__((constructor))
static void apnl6_shim_ctor(void) {
    char exe[256];
    ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
    if (n <= 0) return;
    exe[n] = '\0';
    const char *slash = strrchr(exe, '/');
    const char *base = slash ? (slash + 1) : exe;
    if (strcmp(base, "apnl6") == 0) {
        g_is_apnl6 = 1;
    }
}

static void ensure_init(void) {
    if (g_init_done) return;
    if (!g_real_send) {
        g_real_send = (vmost_send_fn)dlsym(RTLD_NEXT, "vmostMostMsgSend");
    }
    if (!g_real_connect) {
        g_real_connect = (vmost_connect_fn)dlsym(RTLD_NEXT, "vmostConnect");
    }
    if (g_is_apnl6 && g_obs_fd < 0) {
        int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd >= 0) {
            memset(&g_obs_addr, 0, sizeof(g_obs_addr));
            g_obs_addr.sun_family = AF_UNIX;
            strncpy(g_obs_addr.sun_path, HUD_OEM_OBS_SOCK_PATH, sizeof(g_obs_addr.sun_path) - 1);

            memset(&g_log_addr, 0, sizeof(g_log_addr));
            g_log_addr.sun_family = AF_UNIX;
            strncpy(g_log_addr.sun_path, HUD_LOG_INGEST_SOCK_PATH, sizeof(g_log_addr.sun_path) - 1);

            g_obs_fd = fd;
        }
    }
    g_init_done = 1;
    if (g_is_apnl6 && !g_banner_sent && g_obs_fd >= 0) {
        g_banner_sent = 1;
        char msg[128];
        int m = snprintf(msg, sizeof(msg), "[APNL6_SHIM] armed pid=%ld", (long)getpid());
        if (m > 0) send_dgram(&g_log_addr, msg, (size_t)m);
    }
}

static void shim_msg_cb(const VMost_Msg_t *msg, void *user_data) {
    if (g_is_apnl6 && msg && msg->fblock_id == HUD_FBLOCK_ID && msg->inst_id == HUD_INST_ID &&
        msg->func_id == HUD_FUNC_CREATE_INSTANCE &&
        (msg->op_type == 0x0Du || msg->op_type == 0x0Cu) &&
        msg->data && msg->data_len >= 4) {
        uint16_t handle = rd_be16(msg->data);
        uint16_t inst_id = rd_be16(msg->data + 2);
        if (track_has_handle(handle) && inst_id != 0) {
            track_add_inst(inst_id);
            char line[128];
            int n = snprintf(line, sizeof(line),
                             "[APNL6_SHIM] learned OEM Frame handle=%u -> inst=0x%04x",
                             (unsigned)handle, (unsigned)inst_id);
            if (n > 0) shim_log_line(line);
        }
    }
    if (g_real_msg_cb) {
        g_real_msg_cb(msg, g_real_user_data ? g_real_user_data : user_data);
    }
}

int vmostConnect(VMost_MsgReceivedCb msg_cb, void *user_data, uint8_t use_glib_mainloop) {
    ensure_init();
    if (!g_real_connect) return -1;
    if (g_is_apnl6 && msg_cb) {
        g_real_msg_cb = msg_cb;
        g_real_user_data = user_data;
        return g_real_connect(shim_msg_cb, user_data, use_glib_mainloop);
    }
    return g_real_connect(msg_cb, user_data, use_glib_mainloop);
}

int vmostMostMsgSend(VMost_Msg_t *msg) {
    ensure_init();

    if (g_is_apnl6 && msg && msg->fblock_id == HUD_FBLOCK_ID && msg->inst_id == HUD_INST_ID && msg->data) {
        HudOemEvent ev;
        memset(&ev, 0, sizeof(ev));
        ev.magic[0] = HUD_OEM_MAGIC_0;
        ev.magic[1] = HUD_OEM_MAGIC_1;
        ev.func_id  = msg->func_id;
        ev.op_type  = (uint16_t)(msg->op_type & 0xFFFFu);

        int emit = 0;
        if (msg->func_id == HUD_FUNC_CREATE_INSTANCE && msg->data_len >= 3) {
            uint16_t handle = rd_be16(msg->data);
            uint8_t obj_type = msg->data[2];
            if (obj_type == HUD_TYPE_FRAME) {
                track_add_handle(handle);
            }
        } else if (msg->func_id == HUD_FUNC_SET_VISIBILITY && msg->data_len >= 3) {
            uint16_t obj_inst = rd_be16(msg->data);
            if (track_is_frame_inst(obj_inst)) {
                ev.kind     = HUD_OEM_EV_SET_VIS;
                ev.obj_inst = obj_inst;
                ev.val      = msg->data[2];
                emit = 1;
            }
        } else if (msg->func_id == HUD_FUNC_RELEASE_INSTANCE && msg->data_len >= 2) {
            uint16_t obj_inst = rd_be16(msg->data);
            if (track_is_frame_inst(obj_inst)) {
                track_remove_inst(obj_inst);
                ev.kind     = HUD_OEM_EV_RELEASE;
                ev.obj_inst = obj_inst;
                emit = 1;
            }
        } else if (msg->func_id == HUD_FUNC_SWITCH_VISIBILITY && msg->data_len >= 4) {
            uint16_t inst_off = rd_be16(msg->data);
            uint16_t inst_on  = rd_be16(msg->data + 2);
            if (track_is_frame_inst(inst_off) || track_is_frame_inst(inst_on)) {
                if (inst_on != 0) track_add_inst(inst_on);
                ev.kind       = HUD_OEM_EV_SWITCH_VIS;
                ev.obj_inst   = inst_off;
                ev.extra_inst = inst_on;
                emit = 1;
            }
        }
        if (emit) {
            send_dgram(&g_obs_addr, &ev, sizeof(ev));
        }
    }

    if (!g_real_send) return -1;
    return g_real_send(msg);
}
