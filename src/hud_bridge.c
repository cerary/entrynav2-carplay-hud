/*
 * hud_bridge.c - CarPlay iAP2 RGD -> EntryNav2 MOST HUDTerminal (0x82/0x00) live bridge
 *
 * Receives iAP2 0x5201 / 0x5202 / 0x5203 / 0x5204 packets over /tmp/carplay_rgd.sock
 * from carplay-shim.so and renders maneuver icon (1.GuidingIcon 120x72), lane guidance
 * (1.LaneGuidance 184x17), distance, unit, and road name on MOST FBlock 0x82/0x00.
 */

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "hud_render.h"
#include "iap2_rgd.h"
#include "vmost_api.h"

#define HUD_LOG_RING_CAP    (64 * 1024)
#define HUD_LOCAL_FILE_CAP  (32 * 1024)
#define HUD_LOG_MAX_CLIENTS 4

/* Creation handles */
enum {
    H_FRAME = 1,
    H_DIST  = 2,
    H_UNIT  = 3,
    H_STREET = 4,
    H_ICON1 = 5,
    H_ICON2 = 6,
    H_LANE1 = 7,
    H_LANE2 = 8,
    H_MAX   = 16
};

static volatile sig_atomic_t g_running = 1;
static volatile sig_atomic_t g_term_sig = 0;
static const char * volatile g_stage = "init";
static FILE *g_log_fp = NULL;
static FILE *g_ev_fp = NULL;
static int g_force_ascii = 0;

static char   g_log_ring[HUD_LOG_RING_CAP];
static size_t g_log_ring_head = 0;
static size_t g_log_ring_len = 0;
static int    g_log_stream_listen_fd = -1;
static int    g_log_ingest_fd = -1;
static int    g_log_clients[HUD_LOG_MAX_CLIENTS] = { -1, -1, -1, -1 };

static uint16_t g_created_inst[H_MAX];
static volatile int g_created_seen[H_MAX];
static volatile int g_mhp_ready = 0;
static volatile uint16_t g_queried_w = 0;
static volatile uint16_t g_queried_h = 0;
static volatile uint16_t g_queried_inst = 0;
static volatile uint64_t g_factory_busy_until_ms = 0;
static volatile int g_hud_opening = 0;
static volatile int g_hud_error_seen = 0;
static volatile int g_hud_err_streak = 0;

static uint16_t g_icon_w = 120;
static uint16_t g_icon_h = 72;
static uint16_t g_lane_w = 184;
static uint16_t g_lane_h = 17;

typedef struct {
    int      open;
    int      shadows_reg;
    uint16_t dev;
    uint16_t frame_id;
    uint16_t dist_id;
    uint16_t unit_id;
    uint16_t street_id;
    uint16_t icon1_id;
    uint16_t icon2_id;
    uint16_t lane1_id;
    uint16_t lane2_id;
    uint16_t icon_front;
    uint16_t lane_front;
    uint8_t  lane_was_visible;
    int      is_vis_supported;
    int      vis_poll_ever_replied;
    int      vis_raw_logs;
    int      frame_vis_known;
    uint8_t  frame_vis;
    int      icon_vis_known;
    uint8_t  icon_vis;
    int      oem_preempted;
    int      need_full_restore;
    uint64_t oem_preempt_since_ms;
    uint64_t last_vis_poll_ms;
    uint64_t last_refresh_ms;
    uint32_t last_hash;
    uint32_t last_icon_hash;
    uint32_t last_lane_hash;
    uint64_t last_keepalive_ms;
    uint64_t last_vis_assert_ms;
    char     last_dist[32];
    char     last_unit[16];
    char     last_street[HUD_STR_MAX];
} HudSession;

static HudSession g_hud;

#ifdef HUD_BRIDGE_HOST_TEST
static uint64_t g_test_now_ms = 0;
static uint64_t now_ms(void) {
    return g_test_now_ms;
}
#else
static uint64_t now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}
#endif

static void log_ring_append(const char *data, size_t len) {
    for (size_t i = 0; i < len; i++) {
        g_log_ring[g_log_ring_head] = data[i];
        g_log_ring_head = (g_log_ring_head + 1) % HUD_LOG_RING_CAP;
        if (g_log_ring_len < HUD_LOG_RING_CAP) g_log_ring_len++;
    }
}

static void log_client_send_best_effort(int fd, const char *data, size_t len, int idx) {
    if (fd < 0 || !data || len == 0) return;
    ssize_t rc = send(fd, data, len, MSG_NOSIGNAL | MSG_DONTWAIT);
    if (rc < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        close(fd);
        g_log_clients[idx] = -1;
    }
}

static void log_stream_emit_raw(const char *line, size_t len) {
    if (!line || len == 0) return;
    log_ring_append(line, len);
    for (int i = 0; i < HUD_LOG_MAX_CLIENTS; i++) {
        if (g_log_clients[i] >= 0) {
            log_client_send_best_effort(g_log_clients[i], line, len, i);
        }
    }
}

static void log_stream_emit(const char *tag, const char *msg) {
    char buf[768];
    int n = snprintf(buf, sizeof(buf), "%s %s\n", tag, msg ? msg : "");
    if (n <= 0) return;
    size_t len = (size_t)n;
    if (len >= sizeof(buf)) {
        len = sizeof(buf) - 1;
        buf[len - 1] = '\n';
    }
    log_stream_emit_raw(buf, len);
}

static void log_stream_accept_clients(void) {
    if (g_log_stream_listen_fd < 0) return;
    for (;;) {
        int cfd = accept(g_log_stream_listen_fd, NULL, NULL);
        if (cfd < 0) break;
        int flags = fcntl(cfd, F_GETFL, 0);
        if (flags >= 0) fcntl(cfd, F_SETFL, flags | O_NONBLOCK);
        int slot = -1;
        for (int i = 0; i < HUD_LOG_MAX_CLIENTS; i++) {
            if (g_log_clients[i] < 0) {
                slot = i;
                break;
            }
        }
        if (slot < 0) {
            /* Evict oldest client slot 0 */
            close(g_log_clients[0]);
            g_log_clients[0] = -1;
            slot = 0;
        }
        g_log_clients[slot] = cfd;
        /* Replay in-memory ring buffer snapshot to newly attached phone client */
        if (g_log_ring_len > 0) {
            size_t start = (g_log_ring_head + HUD_LOG_RING_CAP - g_log_ring_len) % HUD_LOG_RING_CAP;
            if (start + g_log_ring_len <= HUD_LOG_RING_CAP) {
                log_client_send_best_effort(cfd, g_log_ring + start, g_log_ring_len, slot);
            } else {
                size_t first = HUD_LOG_RING_CAP - start;
                log_client_send_best_effort(cfd, g_log_ring + start, first, slot);
                if (g_log_clients[slot] >= 0) {
                    log_client_send_best_effort(cfd, g_log_ring, g_log_ring_len - first, slot);
                }
            }
        }
    }
}

static void log_ingest_drain(void) {
    if (g_log_ingest_fd < 0) return;
    char buf[600];
    for (int i = 0; i < 64; i++) {
        ssize_t n = recv(g_log_ingest_fd, buf, sizeof(buf) - 1, MSG_DONTWAIT);
        if (n <= 0) break;
        buf[n] = '\0';
        while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r')) buf[--n] = '\0';
        if (n > 0) log_stream_emit("[SHIM]", buf);
    }
}

static void bound_local_file(FILE *fp) {
    if (!fp) return;
    long pos = ftell(fp);
    if (pos > HUD_LOCAL_FILE_CAP) {
        rewind(fp);
        if (ftruncate(fileno(fp), 0) != 0) { /* ignore */ }
    }
}

static void event_log(const char *fmt, ...) {
    uint64_t ms = now_ms();
    char body[512];
    int head = snprintf(body, sizeof(body), "[%llu.%03llu] ",
                        (unsigned long long)(ms / 1000ULL), (unsigned long long)(ms % 1000ULL));
    if (head < 0) return;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(body + head, sizeof(body) - (size_t)head, fmt, ap);
    va_end(ap);
    if (n < 0) return;

    log_stream_emit("[EVENT]", body);

    if (g_ev_fp) {
        bound_local_file(g_ev_fp);
        fprintf(g_ev_fp, "%s\n", body);
        fflush(g_ev_fp);
    }
}

static void bridge_log(const char *fmt, ...) {
    uint64_t ms = now_ms();
    char body[512];
    int head = snprintf(body, sizeof(body), "[%llu.%03llu] ",
                        (unsigned long long)(ms / 1000ULL), (unsigned long long)(ms % 1000ULL));
    if (head < 0) return;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(body + head, sizeof(body) - (size_t)head, fmt, ap);
    va_end(ap);
    if (n < 0) return;

    printf("%s\n", body);
    fflush(stdout);

    log_stream_emit("[BRIDGE]", body);

    if (g_log_fp) {
        bound_local_file(g_log_fp);
        fprintf(g_log_fp, "%s\n", body);
        fflush(g_log_fp);
    }
}

static void on_term_sig(int sig) {
    g_term_sig = sig;
    g_running = 0;
}

static void on_crash_sig(int sig) {
    fprintf(stderr, "\n[hud_bridge CRASH] sig=%d stage=%s\n", sig, g_stage ? g_stage : "?");
    fflush(stderr);
    _exit(128 + sig);
}

static void put_be16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFF);
}

static void put_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)((v >> 24) & 0xFF);
    p[1] = (uint8_t)((v >> 16) & 0xFF);
    p[2] = (uint8_t)((v >> 8) & 0xFF);
    p[3] = (uint8_t)(v & 0xFF);
}

static uint16_t get_be16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static int is_our_handle(uint16_t h) {
    return h >= H_FRAME && h <= H_LANE2;
}

static void on_net_event(uint32_t net_event, void *user_data) {
    (void)user_data;
    bridge_log("[NET_EVENT] code=0x%08x", net_event);
    event_log("[NET_EVENT] code=0x%08x", net_event);
}

static void on_most_msg(const VMost_Msg_t *msg, void *user_data) {
    (void)user_data;
    if (!msg) return;

    if (msg->fblock_id == 0xF1 && msg->inst_id == 0x06 &&
        (msg->func_id == 0x0001 || msg->func_id == 0x0005) &&
        msg->op_type == VMOST_OP_STATUS && msg->data_len >= 8) {
        g_mhp_ready = 1;
        return;
    }

    if (msg->fblock_id == HUD_FBLOCK_ID) {
        if (msg->op_type == VMOST_OP_ERROR || msg->op_type == 0x09) {
            if (msg->func_id == HUD_FUNC_IS_VISIBLE) {
                if (g_hud.is_vis_supported) {
                    g_hud.is_vis_supported = 0;
                    bridge_log("[HUD_VIS] IsVisible(0x0205) unsupported (op=0x%02x); disabling poll", msg->op_type);
                    event_log("[HUD_VIS] IsVisible(0x0205) unsupported (op=0x%02x); disabling poll", msg->op_type);
                }
                return;
            }
            char hex[32];
            size_t hpos = 0;
            uint16_t ncopy = msg->data_len > 8 ? 8 : msg->data_len;
            for (uint16_t i = 0; i < ncopy && hpos + 3 < sizeof(hex); i++) {
                hpos += (size_t)snprintf(hex + hpos, sizeof(hex) - hpos, "%02x", msg->data ? msg->data[i] : 0);
            }
            if (hpos == 0) snprintf(hex, sizeof(hex), "-");
            g_hud_err_streak++;
            int is_fatal_func = (msg->func_id == HUD_FUNC_CREATE_INSTANCE ||
                                 msg->func_id == HUD_FUNC_FRAME_ADD_ITEM ||
                                 msg->func_id == HUD_FUNC_SET_VISIBILITY ||
                                 msg->func_id == HUD_FUNC_SWITCH_VISIBILITY ||
                                 msg->func_id == HUD_FUNC_RELEASE_INSTANCE ||
                                 msg->func_id == HUD_FUNC_TERMINAL_INTERFACE);
            if (is_fatal_func || g_hud_err_streak >= 3) {
                g_hud_error_seen = 1;
            }
            bridge_log("[HUD_ERR] func=0x%04x op=0x%02x len=%u data=%s streak=%d",
                       msg->func_id, msg->op_type, msg->data_len, hex, g_hud_err_streak);
            event_log("[HUD_ERR] func=0x%04x op=0x%02x len=%u data=%s streak=%d street='%s' dist='%s'",
                      msg->func_id, msg->op_type, msg->data_len, hex, g_hud_err_streak,
                      g_hud.last_street, g_hud.last_dist);
            return;
        }
        if (msg->func_id == HUD_FUNC_CREATE_INSTANCE &&
            (msg->op_type == 0x0D || msg->op_type == 0x0C) &&
            msg->data && msg->data_len >= 4) {
            uint16_t handle = get_be16(msg->data);
            uint16_t inst_id = get_be16(msg->data + 2);
            if (is_our_handle(handle)) {
                g_created_inst[handle] = inst_id;
                g_created_seen[handle] = 1;
                bridge_log("[HUD_RX] CREATE handle=%u -> inst=0x%04x", (unsigned)handle, (unsigned)inst_id);
            } else if (!g_hud_opening) {
                /* Another client (factory EBNavi or Kombi overlay) created a HUD instance */
                if (!g_hud.open) {
                    g_factory_busy_until_ms = now_ms() + 8000ULL;
                } else if (!g_hud.oem_preempted) {
                    g_hud.oem_preempted = 1;
                    g_hud.oem_preempt_since_ms = now_ms();
                }
                bridge_log("[HUD_RX] EXTERNAL CREATE handle=%u inst=0x%04x -> yield",
                           (unsigned)handle, (unsigned)inst_id);
                event_log("[HUD_RX] EXTERNAL CREATE handle=%u inst=0x%04x -> yield",
                          (unsigned)handle, (unsigned)inst_id);
            }
            return;
        }
        if (msg->func_id == HUD_FUNC_IS_VISIBLE) {
            if (g_hud.vis_raw_logs < 8) {
                char hex[32];
                size_t hpos = 0;
                uint16_t ncopy = msg->data_len > 8 ? 8 : msg->data_len;
                for (uint16_t i = 0; i < ncopy && hpos + 3 < sizeof(hex); i++) {
                    hpos += (size_t)snprintf(hex + hpos, sizeof(hex) - hpos, "%02x", msg->data ? msg->data[i] : 0);
                }
                if (hpos == 0) snprintf(hex, sizeof(hex), "-");
                bridge_log("[HUD_VIS_RAW] op=0x%02x len=%u data=%s", msg->op_type, msg->data_len, hex);
                g_hud.vis_raw_logs++;
            }
            if ((msg->op_type == 0x0D || msg->op_type == 0x0C || msg->op_type == 0x0E) &&
                msg->data && msg->data_len >= 1) {
                g_hud.vis_poll_ever_replied = 1;
                uint16_t inst = (msg->data_len >= 3) ? get_be16(msg->data) : g_hud.frame_id;
                uint8_t vis = (msg->data_len >= 3) ? (msg->data[2] ? 1 : 0)
                                                   : (msg->data[msg->data_len - 1] ? 1 : 0);
                int vis_changed = 0;
                if (inst == g_hud.frame_id) {
                    if (!g_hud.frame_vis_known || g_hud.frame_vis != vis) vis_changed = 1;
                    g_hud.frame_vis_known = 1;
                    g_hud.frame_vis = vis;
                } else if (inst == g_hud.icon_front || inst == g_hud.icon1_id || inst == g_hud.icon2_id) {
                    if (inst == g_hud.icon_front) {
                        if (!g_hud.icon_vis_known || g_hud.icon_vis != vis) vis_changed = 1;
                        g_hud.icon_vis_known = 1;
                        g_hud.icon_vis = vis;
                    }
                }
                if (vis_changed) {
                    bridge_log("[HUD_VIS] inst=0x%04x vis=%u (frame=%u icon=%u)",
                               (unsigned)inst, (unsigned)vis,
                               (unsigned)g_hud.frame_vis, (unsigned)g_hud.icon_vis);
                    event_log("[HUD_VIS] inst=0x%04x vis=%u (frame=%u icon=%u)",
                              (unsigned)inst, (unsigned)vis,
                              (unsigned)g_hud.frame_vis, (unsigned)g_hud.icon_vis);
                }
                if (g_hud.open && g_hud.last_hash != 0) {
                    int any_hidden = (g_hud.frame_vis_known && g_hud.frame_vis == 0) ||
                                     (g_hud.icon_vis_known && g_hud.icon_vis == 0);
                    if (any_hidden && !g_hud.oem_preempted) {
                        g_hud.oem_preempted = 1;
                        g_hud.oem_preempt_since_ms = now_ms();
                        bridge_log("[HUD_YIELD] OEM prompt active (frame_vis=%u icon_vis=%u); yielding HUD",
                                   (unsigned)g_hud.frame_vis, (unsigned)g_hud.icon_vis);
                        event_log("[HUD_YIELD] OEM prompt active (frame_vis=%u icon_vis=%u); yielding HUD",
                                  (unsigned)g_hud.frame_vis, (unsigned)g_hud.icon_vis);
                    } else if (!any_hidden && g_hud.oem_preempted) {
                        g_hud.oem_preempted = 0;
                        g_hud.need_full_restore = 1;
                        bridge_log("[HUD_RESUME] OEM prompt cleared (frame_vis=%u icon_vis=%u); restoring HUD",
                                   (unsigned)g_hud.frame_vis, (unsigned)g_hud.icon_vis);
                        event_log("[HUD_RESUME] OEM prompt cleared (frame_vis=%u icon_vis=%u); restoring HUD",
                                  (unsigned)g_hud.frame_vis, (unsigned)g_hud.icon_vis);
                    }
                }
            }
            return;
        }
        if (msg->func_id == HUD_FUNC_SET_VISIBILITY && msg->op_type == VMOST_OP_STATUS &&
            msg->data && msg->data_len >= 3) {
            uint16_t inst = get_be16(msg->data);
            uint8_t vis = msg->data[2] ? 1 : 0;
            bridge_log("[HUD_RX] STATUS SET_VIS inst=0x%04x vis=%u", (unsigned)inst, (unsigned)vis);
            event_log("[HUD_RX] STATUS SET_VIS inst=0x%04x vis=%u", (unsigned)inst, (unsigned)vis);
            if (g_hud.open && g_hud.last_hash != 0 &&
                (inst == g_hud.frame_id || inst == g_hud.icon_front)) {
                if (vis == 0 && !g_hud.oem_preempted) {
                    g_hud.oem_preempted = 1;
                    g_hud.oem_preempt_since_ms = now_ms();
                } else if (vis == 1 && g_hud.oem_preempted) {
                    g_hud.oem_preempted = 0;
                    g_hud.need_full_restore = 1;
                }
            }
            return;
        }
        if (msg->func_id == HUD_FUNC_IMAGE_GET_SIZE &&
            (msg->op_type == 0x0D || msg->op_type == 0x0C) &&
            msg->data && msg->data_len >= 6) {
            g_queried_inst = get_be16(msg->data);
            g_queried_w = get_be16(msg->data + 2);
            g_queried_h = get_be16(msg->data + 4);
            if (g_queried_w > 0 && g_queried_h > 0) {
                if (g_queried_inst == g_hud.icon1_id || g_queried_inst == g_hud.icon2_id) {
                    g_icon_w = g_queried_w;
                    g_icon_h = g_queried_h;
                } else if (g_queried_inst == g_hud.lane1_id || g_queried_inst == g_hud.lane2_id) {
                    g_lane_w = g_queried_w;
                    g_lane_h = g_queried_h;
                }
            }
            bridge_log("[HUD_RX] SIZE inst=0x%04x -> %ux%u",
                       (unsigned)g_queried_inst, (unsigned)g_queried_w, (unsigned)g_queried_h);
            return;
        }
        if (msg->op_type == VMOST_OP_STATUS || msg->func_id == 0x0C01 || msg->func_id == HUD_FUNC_RELEASE_INSTANCE) {
            char hex[32];
            size_t hpos = 0;
            uint16_t ncopy = msg->data_len > 8 ? 8 : msg->data_len;
            for (uint16_t i = 0; i < ncopy && hpos + 3 < sizeof(hex); i++) {
                hpos += (size_t)snprintf(hex + hpos, sizeof(hex) - hpos, "%02x", msg->data ? msg->data[i] : 0);
            }
            if (hpos == 0) snprintf(hex, sizeof(hex), "-");
            bridge_log("[HUD_RX] func=0x%04x op=0x%02x len=%u data=%s",
                       msg->func_id, msg->op_type, msg->data_len, hex);
            event_log("[HUD_RX] func=0x%04x op=0x%02x len=%u data=%s",
                      msg->func_id, msg->op_type, msg->data_len, hex);
        }
    }
}

static int send_msg_type(uint16_t dev_addr, uint8_t fb, uint8_t inst, uint16_t func, uint32_t op,
                         uint32_t msg_type, const uint8_t *payload, uint16_t len) {
    static uint8_t empty_buf[4] = { 0, 0, 0, 0 };
    VMost_Msg_t m;
    memset(&m, 0, sizeof(m));
    m.dev_addr = dev_addr;
    m.fblock_id = fb;
    m.inst_id = inst;
    m.func_id = func;
    m.op_type = op;
    m.data_len = len;
    m.data = (payload && len > 0) ? (uint8_t *)payload : empty_buf;
    m.reserved_14 = msg_type;
    return vmostMostMsgSend(&m);
}

static int mhp_is_ready(void) {
    return g_mhp_ready != 0;
}

static int all_core_created(void) {
    return g_created_seen[H_FRAME] && g_created_seen[H_DIST] &&
           g_created_seen[H_UNIT] && g_created_seen[H_STREET] &&
           g_created_seen[H_ICON1];
}

static int all_all_created(void) {
    return all_core_created() && g_created_seen[H_ICON2] &&
           g_created_seen[H_LANE1] && g_created_seen[H_LANE2];
}

static void pump_until(int vmost_fd, int duration_ms, int (*pred)(void)) {
    if (vmost_fd < 0) return;
    uint64_t end = now_ms() + (uint64_t)duration_ms;
    while (g_running && now_ms() < end) {
        if (pred && pred()) break;
        int rem = (int)(end - now_ms());
        if (rem <= 0) break;
        struct pollfd pfd = { .fd = vmost_fd, .events = POLLIN, .revents = 0 };
        int rc = poll(&pfd, 1, rem > 50 ? 50 : rem);
        if (rc > 0 && (pfd.revents & POLLIN)) {
            if (vmostProcessMessages() != 0) break;
        } else if (rc < 0 && errno != EINTR) {
            break;
        }
    }
}

static int send_mhp_conn(uint16_t hud_dev, int open) {
    uint8_t buf[7];
    put_be16(buf, hud_dev);
    buf[2] = HUD_FBLOCK_ID;
    buf[3] = HUD_INST_ID;
    put_be16(buf + 4, HUD_FUNC_TERMINAL_INTERFACE);
    buf[6] = 0x00;
    return send_msg_type(0x0100, 0xF1, 0x05, 0x000C, open ? VMOST_OP_SET : VMOST_OP_GET,
                         0, buf, sizeof(buf));
}

static int send_hud_create(uint16_t dev, uint16_t handle, uint8_t type, uint8_t sub, const char *name) {
    uint8_t buf[128];
    size_t nlen = strlen(name);
    if (nlen > 64) nlen = 64;
    put_be16(buf, handle);
    buf[2] = type;
    buf[3] = sub;
    buf[4] = 0x01;
    memcpy(buf + 5, name, nlen);
    buf[5 + nlen] = 0x00;
    return send_msg_type(dev, HUD_FBLOCK_ID, HUD_INST_ID, HUD_FUNC_CREATE_INSTANCE,
                         VMOST_OP_START_RES_ACK, 2, buf, (uint16_t)(6 + nlen));
}

static int send_hud_add_item(uint16_t dev, uint16_t handle, uint16_t frame_id, uint8_t pos, uint16_t item_id) {
    uint8_t buf[7];
    put_be16(buf, handle);
    put_be16(buf + 2, frame_id);
    buf[4] = pos;
    put_be16(buf + 5, item_id);
    return send_msg_type(dev, HUD_FBLOCK_ID, HUD_INST_ID, HUD_FUNC_FRAME_ADD_ITEM,
                         VMOST_OP_START_RES_ACK, 2, buf, sizeof(buf));
}

static int send_hud_set_vis(uint16_t dev, uint16_t inst_id, uint8_t vis) {
    uint8_t buf[3];
    put_be16(buf, inst_id);
    buf[2] = vis;
    return send_msg_type(dev, HUD_FBLOCK_ID, HUD_INST_ID, HUD_FUNC_SET_VISIBILITY,
                         VMOST_OP_START_RES_ACK, 2, buf, sizeof(buf));
}

static int send_hud_switch_vis(uint16_t dev, uint16_t inst1, uint16_t inst2) {
    uint8_t buf[4];
    put_be16(buf, inst1);
    put_be16(buf + 2, inst2);
    return send_msg_type(dev, HUD_FBLOCK_ID, HUD_INST_ID, HUD_FUNC_SWITCH_VISIBILITY,
                         VMOST_OP_START_RES_ACK, 2, buf, sizeof(buf));
}

static int send_hud_release(uint16_t dev, uint16_t inst_id) {
    uint8_t buf[2];
    put_be16(buf, inst_id);
    return send_msg_type(dev, HUD_FBLOCK_ID, HUD_INST_ID, HUD_FUNC_RELEASE_INSTANCE,
                         VMOST_OP_START_RES_ACK, 2, buf, sizeof(buf));
}

static int send_hud_text(uint16_t dev, uint16_t inst_id, const char *text) {
    uint8_t buf[260];
    put_be16(buf, inst_id);
    size_t enc_len = hud_encode_most_string(text, g_force_ascii, buf + 2, sizeof(buf) - 2);
    return send_msg_type(dev, HUD_FBLOCK_ID, HUD_INST_ID, HUD_FUNC_TEXTAREA_SET_TEXT,
                         VMOST_OP_START_RES_ACK, 2, buf, (uint16_t)(2 + enc_len));
}

static int send_hud_u16_u8(uint16_t dev, uint16_t func, uint32_t op, uint16_t inst_id, uint8_t val) {
    uint8_t buf[3];
    put_be16(buf, inst_id);
    buf[2] = val;
    return send_msg_type(dev, HUD_FBLOCK_ID, HUD_INST_ID, func, op, 2, buf, sizeof(buf));
}

static int send_hud_u16(uint16_t dev, uint16_t func, uint32_t op, uint16_t inst_id) {
    uint8_t buf[2];
    put_be16(buf, inst_id);
    return send_msg_type(dev, HUD_FBLOCK_ID, HUD_INST_ID, func, op, 2, buf, sizeof(buf));
}

static int send_hud_polygon(uint16_t dev, uint16_t inst_id, const HudPolygonCmd *cmd) {
    uint8_t buf[512];
    if (!cmd || cmd->num_pts < 2 || 6 + cmd->num_pts * 4 > (int)sizeof(buf)) return -1;
    put_be16(buf, inst_id);
    put_be16(buf + 2, 0x0000);
    buf[4] = cmd->poly_mode;
    buf[5] = cmd->num_pts;
    for (uint8_t i = 0; i < cmd->num_pts; i++) {
        put_be16(buf + 6 + i * 4, cmd->xy[i * 2]);
        put_be16(buf + 6 + i * 4 + 2, cmd->xy[i * 2 + 1]);
    }
    return send_msg_type(dev, HUD_FBLOCK_ID, HUD_INST_ID, HUD_FUNC_IMAGE_ADD_POLYGON,
                         VMOST_OP_START_RES_ACK, 2, buf, (uint16_t)(6 + cmd->num_pts * 4));
}

static int send_hud_circle(uint16_t dev, uint16_t inst_id, const HudPolygonCmd *cmd) {
    uint8_t buf[19];
    if (!cmd) return -1;
    put_be16(buf + 0, inst_id);
    put_be16(buf + 2, 0x0000);
    buf[4] = cmd->circle_type;
    put_be16(buf + 5, cmd->cx);
    put_be16(buf + 7, cmd->cy);
    put_be16(buf + 9, cmd->radius);
    put_be32(buf + 11, cmd->start_01deg);
    put_be32(buf + 15, cmd->end_01deg);
    return send_msg_type(dev, HUD_FBLOCK_ID, HUD_INST_ID, HUD_FUNC_IMAGE_ADD_CIRCLE,
                         VMOST_OP_START_RES_ACK, 2, buf, sizeof(buf));
}

static void draw_poly_list(uint16_t dev, uint16_t inst_id,
                           const HudPolygonCmd *polys, uint8_t count) {
    send_hud_u16(dev, HUD_FUNC_IMAGE_REMOVE_ALL_ITEMS, VMOST_OP_START_RES_ACK, inst_id);
    int cur_lw = -1, cur_lc = -1, cur_fm = -1, cur_fc = -1;
    for (uint8_t i = 0; i < count; i++) {
        const HudPolygonCmd *p = &polys[i];
        if ((int)p->line_width != cur_lw) {
            send_hud_u16_u8(dev, HUD_FUNC_IMAGE_SET_LINE_WIDTH, VMOST_OP_START_RES_ACK, inst_id, p->line_width);
            cur_lw = p->line_width;
        }
        if ((int)p->color != cur_lc) {
            send_hud_u16_u8(dev, HUD_FUNC_IMAGE_SET_LINE_COLOR, VMOST_OP_SET, inst_id, p->color);
            cur_lc = p->color;
        }
        if (p->kind == HUD_CMD_CIRCLE) {
            if ((int)p->fill_color != cur_fc) {
                send_hud_u16_u8(dev, HUD_FUNC_IMAGE_SET_FILL_COLOR, VMOST_OP_START_RESULT, inst_id, p->fill_color);
                cur_fc = p->fill_color;
            }
            send_hud_circle(dev, inst_id, p);
        } else {
            if ((int)p->fill_mode != cur_fm) {
                send_hud_u16_u8(dev, HUD_FUNC_IMAGE_SET_FILL_MODE, VMOST_OP_START_RESULT, inst_id, p->fill_mode);
                cur_fm = p->fill_mode;
            }
            if ((int)p->fill_color != cur_fc) {
                send_hud_u16_u8(dev, HUD_FUNC_IMAGE_SET_FILL_COLOR, VMOST_OP_START_RESULT, inst_id, p->fill_color);
                cur_fc = p->fill_color;
            }
            send_hud_polygon(dev, inst_id, p);
        }
    }
}

static uint16_t find_hud_dev(void) {
    VMost_FBlock_Registration_t *regs = calloc(1024, sizeof(VMost_FBlock_Registration_t));
    uint32_t cnt = 0;
    uint16_t found = 0;
    if (regs && vmostGetRegisteredFblocks(regs, &cnt) == 0) {
        for (uint32_t i = 0; i < cnt && i < 1024; i++) {
            if (regs[i].fblock_id == HUD_FBLOCK_ID && regs[i].inst_id == HUD_INST_ID &&
                regs[i].dev_addr != 0 && regs[i].dev_addr != 0xFFFF) {
                found = regs[i].dev_addr;
                break;
            }
        }
    }
    free(regs);
    return found ? found : 0x0101;
}

static void hud_session_close(int vmost_fd) {
    if (!g_hud.open && !g_hud.shadows_reg) return;
    g_stage = "hud_session_close";
    uint16_t dev = g_hud.dev ? g_hud.dev : 0x0101;

    if (g_hud.open) {
        if (g_hud.frame_id) send_hud_set_vis(dev, g_hud.frame_id, 0);
        const uint16_t rel_ids[] = {
            g_hud.lane2_id, g_hud.lane1_id,
            g_hud.icon2_id, g_hud.icon1_id,
            g_hud.street_id, g_hud.unit_id, g_hud.dist_id,
            g_hud.frame_id
        };
        int any = 0;
        for (size_t i = 0; i < sizeof(rel_ids) / sizeof(rel_ids[0]); i++) {
            if (rel_ids[i]) {
                send_hud_release(dev, rel_ids[i]);
                any = 1;
            }
        }
        if (any) {
            vmostMostPacketizerFlush(dev, HUD_FBLOCK_ID, HUD_INST_ID, HUD_FUNC_TERMINAL_INTERFACE, 0);
            if (vmost_fd >= 0) pump_until(vmost_fd, 400, NULL);
        }
        send_mhp_conn(dev, 0);
        if (vmost_fd >= 0) pump_until(vmost_fd, 200, NULL);
    }

    if (g_hud.shadows_reg) {
        vmostFblockShadowDeregister(HUD_FBLOCK_ID, HUD_INST_ID);
        vmostFblockShadowDeregister(0xF1, 0x06);
        vmostFblockShadowDeregister(0xF1, 0x00);
    }
    memset(&g_hud, 0, sizeof(g_hud));
    g_hud_err_streak = 0;
    bridge_log("HUD session closed cleanly");
    event_log("HUD session closed cleanly");
}

static int hud_session_open(int vmost_fd, uint16_t dev_override) {
    g_stage = "hud_session_open";
    g_hud_opening = 1;
    memset(&g_hud, 0, sizeof(g_hud));
    memset((void *)g_created_inst, 0, sizeof(g_created_inst));
    memset((void *)g_created_seen, 0, sizeof(g_created_seen));
    g_mhp_ready = 0;
    g_hud_error_seen = 0;
    g_hud_err_streak = 0;

    uint16_t dev = dev_override ? dev_override : find_hud_dev();
    g_hud.dev = dev;

    int s1 = vmostFblockShadowRegister(0xF1, 0x06);
    int s2 = vmostFblockShadowRegister(0xF1, 0x00);
    int s3 = vmostFblockShadowRegister(HUD_FBLOCK_ID, HUD_INST_ID);
    g_hud.shadows_reg = 1;
    bridge_log("Opening HUD session dev=0x%04x shadows=(%d,%d,%d)", (unsigned)dev, s1, s2, s3);
    pump_until(vmost_fd, 250, NULL);

    send_mhp_conn(dev, 1);
    pump_until(vmost_fd, 300, mhp_is_ready);
    bridge_log("MHP ready=%d", (int)g_mhp_ready);

    for (int attempt = 0; attempt < 2 && !all_all_created(); attempt++) {
        if (attempt > 0) {
            bridge_log("Retrying missing HUD CREATE_INSTANCE handles (attempt=%d)...", attempt + 1);
            g_mhp_ready = 0;
            send_mhp_conn(dev, 1);
            pump_until(vmost_fd, 800, mhp_is_ready);
        }
        if (!g_created_seen[H_FRAME])  send_hud_create(dev, H_FRAME,  HUD_TYPE_FRAME,    0x00, "TopFrame");
        if (!g_created_seen[H_DIST])   send_hud_create(dev, H_DIST,   HUD_TYPE_TEXTAREA, 0x00, "Distance");
        if (!g_created_seen[H_UNIT])   send_hud_create(dev, H_UNIT,   HUD_TYPE_TEXTAREA, 0x00, "Unit");
        if (!g_created_seen[H_STREET]) send_hud_create(dev, H_STREET, HUD_TYPE_TEXTAREA, 0x00, "ComingStreet");
        if (!g_created_seen[H_ICON1])  send_hud_create(dev, H_ICON1,  HUD_TYPE_IMAGE,    0x00, "1.GuidingIcon");
        if (!g_created_seen[H_ICON2])  send_hud_create(dev, H_ICON2,  HUD_TYPE_IMAGE,    0x00, "2.GuidingIcon");
        if (!g_created_seen[H_LANE1])  send_hud_create(dev, H_LANE1,  HUD_TYPE_IMAGE,    0x00, "1.LaneGuidance");
        if (!g_created_seen[H_LANE2])  send_hud_create(dev, H_LANE2,  HUD_TYPE_IMAGE,    0x00, "2.LaneGuidance");

        int frc = vmostMostPacketizerFlush(dev, HUD_FBLOCK_ID, HUD_INST_ID, HUD_FUNC_TERMINAL_INTERFACE, 0);
        if (frc != 0) bridge_log("Flush(create) -> %d (%s)", frc, vmostErrToString(frc));
        pump_until(vmost_fd, 3500, all_all_created);
        if (all_core_created() && attempt == 0 && !all_all_created()) {
            /* Brief extra settle for optional 2nd buffer / lanes */
            pump_until(vmost_fd, 400, all_all_created);
            break;
        }
    }

    g_hud.frame_id  = g_created_seen[H_FRAME]  ? g_created_inst[H_FRAME]  : 0;
    g_hud.dist_id   = g_created_seen[H_DIST]   ? g_created_inst[H_DIST]   : 0;
    g_hud.unit_id   = g_created_seen[H_UNIT]   ? g_created_inst[H_UNIT]   : 0;
    g_hud.street_id = g_created_seen[H_STREET] ? g_created_inst[H_STREET] : 0;
    g_hud.icon1_id  = g_created_seen[H_ICON1]  ? g_created_inst[H_ICON1]  : 0;
    g_hud.icon2_id  = g_created_seen[H_ICON2]  ? g_created_inst[H_ICON2]  : 0;
    g_hud.lane1_id  = g_created_seen[H_LANE1]  ? g_created_inst[H_LANE1]  : 0;
    g_hud.lane2_id  = g_created_seen[H_LANE2]  ? g_created_inst[H_LANE2]  : 0;
    g_hud.open = 1;

    if (!all_core_created()) {
        bridge_log("HUD open FAILED: missing core InstanceIDs (frame=%u dist=%u unit=%u street=%u icon1=%u)",
                   g_hud.frame_id, g_hud.dist_id, g_hud.unit_id, g_hud.street_id, g_hud.icon1_id);
        g_hud_opening = 0;
        hud_session_close(vmost_fd);
        return -1;
    }
    g_hud_opening = 0;
    g_factory_busy_until_ms = 0;

    send_hud_add_item(dev, 20, g_hud.frame_id, 0x14, g_hud.dist_id);
    send_hud_add_item(dev, 21, g_hud.frame_id, 0x14, g_hud.unit_id);
    send_hud_add_item(dev, 22, g_hud.frame_id, 0x14, g_hud.street_id);
    send_hud_add_item(dev, 23, g_hud.frame_id, 0x14, g_hud.icon1_id);
    if (g_hud.icon2_id) send_hud_add_item(dev, 24, g_hud.frame_id, 0x14, g_hud.icon2_id);
    if (g_hud.lane1_id) send_hud_add_item(dev, 25, g_hud.frame_id, 0x14, g_hud.lane1_id);
    if (g_hud.lane2_id) send_hud_add_item(dev, 26, g_hud.frame_id, 0x14, g_hud.lane2_id);

    send_hud_u16(dev, HUD_FUNC_IMAGE_GET_SIZE, VMOST_OP_START_RES_ACK, g_hud.icon1_id);
    if (g_hud.lane1_id) {
        send_hud_u16(dev, HUD_FUNC_IMAGE_GET_SIZE, VMOST_OP_START_RES_ACK, g_hud.lane1_id);
    }

    send_hud_set_vis(dev, g_hud.dist_id, 1);
    send_hud_set_vis(dev, g_hud.unit_id, 1);
    send_hud_set_vis(dev, g_hud.street_id, 1);
    send_hud_set_vis(dev, g_hud.icon1_id, 1);
    if (g_hud.icon2_id) send_hud_set_vis(dev, g_hud.icon2_id, 0);
    if (g_hud.lane1_id) send_hud_set_vis(dev, g_hud.lane1_id, 0);
    if (g_hud.lane2_id) send_hud_set_vis(dev, g_hud.lane2_id, 0);

    g_hud.icon_front = g_hud.icon1_id;
    g_hud.lane_front = g_hud.lane1_id;
    g_hud.is_vis_supported = 1;
    g_hud.frame_vis_known = 0;
    g_hud.frame_vis = 1;
    g_hud.icon_vis_known = 0;
    g_hud.icon_vis = 1;
    g_hud.oem_preempted = 0;
    g_hud.need_full_restore = 0;
    g_hud.oem_preempt_since_ms = 0;
    g_hud.last_vis_poll_ms = now_ms();
    g_hud.last_refresh_ms = now_ms();
    g_hud.last_keepalive_ms = now_ms();
    g_hud.last_vis_assert_ms = 0;
    vmostMostPacketizerFlush(dev, HUD_FBLOCK_ID, HUD_INST_ID, HUD_FUNC_TERMINAL_INTERFACE, 0);
    pump_until(vmost_fd, 150, NULL);

    bridge_log("HUD ready: frame=0x%04x icon=(0x%04x,0x%04x %ux%u) lane=(0x%04x,0x%04x %ux%u)",
               g_hud.frame_id, g_hud.icon1_id, g_hud.icon2_id, g_icon_w, g_icon_h,
               g_hud.lane1_id, g_hud.lane2_id, g_lane_w, g_lane_h);
    event_log("HUD ready: frame=0x%04x icon=(0x%04x,0x%04x %ux%u) lane=(0x%04x,0x%04x %ux%u)",
              g_hud.frame_id, g_hud.icon1_id, g_hud.icon2_id, g_icon_w, g_icon_h,
              g_hud.lane1_id, g_hud.lane2_id, g_lane_w, g_lane_h);
    return 0;
}

static void hud_session_poll_vis(int vmost_fd, uint64_t tnow) {
    if (!g_hud.open || !g_hud.is_vis_supported || g_hud.frame_id == 0) return;
    uint16_t dev = g_hud.dev;
    send_hud_u16(dev, HUD_FUNC_IS_VISIBLE, VMOST_OP_START_RES_ACK, g_hud.frame_id);
    if (g_hud.icon_front) {
        send_hud_u16(dev, HUD_FUNC_IS_VISIBLE, VMOST_OP_START_RES_ACK, g_hud.icon_front);
    }
    vmostMostPacketizerFlush(dev, HUD_FBLOCK_ID, HUD_INST_ID, HUD_FUNC_TERMINAL_INTERFACE, 0);
    g_hud.last_vis_poll_ms = tnow;
    pump_until(vmost_fd, 25, NULL);
}

static void hud_session_render_frame(int vmost_fd, const HudRenderFrame *frame, int force_full) {
    if (!g_hud.open || !frame || !frame->visible) return;
    if (g_hud.oem_preempted && !force_full) return;
    if (!force_full && frame->content_hash == g_hud.last_hash) return;
    g_stage = "hud_session_render";

    uint16_t dev = g_hud.dev;
    uint64_t tnow = now_ms();

    /* GuidingIcon (120x72): redraw on geometry change OR explicit full restore/refresh */
    if (force_full || frame->icon_hash != g_hud.last_icon_hash) {
        uint16_t icon_back = (g_hud.icon2_id && g_hud.icon_front == g_hud.icon1_id)
                                 ? g_hud.icon2_id
                                 : g_hud.icon1_id;
        int icon_double = (g_hud.icon2_id != 0 && icon_back != g_hud.icon_front);
        if (!icon_double || force_full) {
            send_hud_set_vis(dev, icon_back, 0);
        }
        draw_poly_list(dev, icon_back, frame->icon_polys, frame->icon_poly_count);
        if (icon_double && !force_full) {
            send_hud_switch_vis(dev, g_hud.icon_front, icon_back);
            g_hud.icon_front = icon_back;
        } else {
            /* Show new buffer first so periodic 12s refresh never flashes a blank frame */
            send_hud_set_vis(dev, icon_back, 1);
            if (icon_double) {
                send_hud_set_vis(dev, g_hud.icon_front, 0);
            }
            g_hud.icon_front = icon_back;
        }
        g_hud.last_icon_hash = frame->icon_hash;
    }

    /* Separate LaneGuidance (184x17) slot: kept hidden when composited inside GuidingIcon */
    if (g_hud.lane1_id && (force_full || frame->lane_hash != g_hud.last_lane_hash)) {
        if (frame->lane_visible && frame->lane_poly_count > 0) {
            uint16_t lane_back = (g_hud.lane2_id && g_hud.lane_front == g_hud.lane1_id)
                                     ? g_hud.lane2_id
                                     : g_hud.lane1_id;
            int lane_double = (g_hud.lane2_id != 0 && g_hud.lane_was_visible && lane_back != g_hud.lane_front);
            if (!lane_double && g_hud.lane_was_visible) {
                send_hud_set_vis(dev, lane_back, 0);
            }
            draw_poly_list(dev, lane_back, frame->lane_polys, frame->lane_poly_count);
            if (lane_double && !force_full) {
                send_hud_switch_vis(dev, g_hud.lane_front, lane_back);
                g_hud.lane_front = lane_back;
            } else {
                if (g_hud.lane2_id) {
                    uint16_t other = (lane_back == g_hud.lane1_id) ? g_hud.lane2_id : g_hud.lane1_id;
                    send_hud_set_vis(dev, other, 0);
                }
                send_hud_set_vis(dev, lane_back, 1);
                g_hud.lane_front = lane_back;
            }
            g_hud.lane_was_visible = 1;
        } else if (g_hud.lane_was_visible || force_full) {
            send_hud_set_vis(dev, g_hud.lane1_id, 0);
            if (g_hud.lane2_id) send_hud_set_vis(dev, g_hud.lane2_id, 0);
            g_hud.lane_was_visible = 0;
        }
        g_hud.last_lane_hash = frame->lane_hash;
    }

    /* Update text fields on change, OR re-send all fields during full restore/refresh */
    if (force_full || strcmp(g_hud.last_dist, frame->dist_text) != 0) {
        send_hud_text(dev, g_hud.dist_id, frame->dist_text);
        snprintf(g_hud.last_dist, sizeof(g_hud.last_dist), "%s", frame->dist_text);
    }
    if (force_full || strcmp(g_hud.last_unit, frame->unit_text) != 0) {
        send_hud_text(dev, g_hud.unit_id, frame->unit_text);
        snprintf(g_hud.last_unit, sizeof(g_hud.last_unit), "%s", frame->unit_text);
    }
    if (force_full || strcmp(g_hud.last_street, frame->street_text) != 0) {
        send_hud_text(dev, g_hud.street_id, frame->street_text);
        snprintf(g_hud.last_street, sizeof(g_hud.last_street), "%s", frame->street_text);
    }

    /* Assert frame visibility only on initial draw or explicit full restore/refresh (never on dist ticks) */
    if (g_hud.last_hash == 0 || force_full) {
        send_hud_set_vis(dev, g_hud.frame_id, 1);
        send_hud_set_vis(dev, g_hud.dist_id, 1);
        send_hud_set_vis(dev, g_hud.unit_id, 1);
        send_hud_set_vis(dev, g_hud.street_id, 1);
        if (g_hud.icon_front) send_hud_set_vis(dev, g_hud.icon_front, 1);
        if (g_hud.lane_was_visible && g_hud.lane_front) {
            send_hud_set_vis(dev, g_hud.lane_front, 1);
        }
        g_hud.last_vis_assert_ms = tnow;
        g_hud.last_refresh_ms = tnow;
    }

    int frc = vmostMostPacketizerFlush(dev, HUD_FBLOCK_ID, HUD_INST_ID, HUD_FUNC_TERMINAL_INTERFACE, 0);
    if (frc != 0) {
        bridge_log("Flush(render) -> %d (%s)", frc, vmostErrToString(frc));
        event_log("Flush(render) -> %d (%s)", frc, vmostErrToString(frc));
    } else {
        g_hud_err_streak = 0;
    }
    g_hud.last_hash = frame->content_hash;
    g_hud.last_keepalive_ms = now_ms();
    pump_until(vmost_fd, 60, NULL);
}

static int bind_unix_sock(const char *path, int type, int do_listen) {
    unlink(path);
    int fd = socket(AF_UNIX, type | SOCK_NONBLOCK, 0);
    if (fd < 0) {
        perror("socket");
        return -1;
    }
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", path);
    if (bind(fd, (const struct sockaddr *)&addr, sizeof(addr)) != 0) {
        perror("bind");
        close(fd);
        return -1;
    }
    chmod(path, 0666);
    if (do_listen && listen(fd, HUD_LOG_MAX_CLIENTS) != 0) {
        perror("listen");
        close(fd);
        return -1;
    }
    return fd;
}

static int bind_rgd_socket(void) {
    return bind_unix_sock(CARPLAY_RGD_SOCK_PATH, SOCK_DGRAM, 0);
}

static void bind_log_sockets(void) {
    g_log_stream_listen_fd = bind_unix_sock(HUD_LOG_STREAM_SOCK_PATH, SOCK_STREAM, 1);
    g_log_ingest_fd = bind_unix_sock(HUD_LOG_INGEST_SOCK_PATH, SOCK_DGRAM, 0);
}

static void close_log_sockets(void) {
    for (int i = 0; i < HUD_LOG_MAX_CLIENTS; i++) {
        if (g_log_clients[i] >= 0) {
            close(g_log_clients[i]);
            g_log_clients[i] = -1;
        }
    }
    if (g_log_stream_listen_fd >= 0) {
        close(g_log_stream_listen_fd);
        g_log_stream_listen_fd = -1;
        unlink(HUD_LOG_STREAM_SOCK_PATH);
    }
    if (g_log_ingest_fd >= 0) {
        close(g_log_ingest_fd);
        g_log_ingest_fd = -1;
        unlink(HUD_LOG_INGEST_SOCK_PATH);
    }
}

static uint64_t hud_bridge_tick_active(int vmost_fd, const HudRenderFrame *frame, int state_dirty, uint64_t tnow) {
    if (!g_hud.open || !frame || !frame->visible) return tnow;

    if (g_hud.last_hash != 0 && g_hud.is_vis_supported &&
        tnow >= g_hud.last_vis_poll_ms &&
        (tnow - g_hud.last_vis_poll_ms) >= 1000ULL) {
        hud_session_poll_vis(vmost_fd, tnow);
        tnow = now_ms();
    }
    if (g_hud.oem_preempted) {
        /* Yield silently while OEM speed-camera/alert prompt is active.
         * Only probe-restore on timeout if 0x0205 visibility polling is NOT actively reporting vis=0. */
        if (tnow >= g_hud.oem_preempt_since_ms &&
            (tnow - g_hud.oem_preempt_since_ms) >= 15000ULL) {
            g_hud.oem_preempt_since_ms = tnow;
            if (!g_hud.vis_poll_ever_replied) {
                bridge_log("[HUD_PROBE] OEM yield >15s; attempting gentle restore");
                event_log("[HUD_PROBE] OEM yield >15s; attempting gentle restore");
                g_hud.oem_preempted = 0;
                g_hud.need_full_restore = 0;
                hud_session_render_frame(vmost_fd, frame, 1);
                tnow = now_ms();
            } else {
                bridge_log("[HUD_YIELD_HOLD] OEM still active per 0x0205 (frame=%u icon=%u)",
                           (unsigned)g_hud.frame_vis, (unsigned)g_hud.icon_vis);
            }
        }
    } else if (g_hud.need_full_restore || g_hud.last_hash == 0) {
        g_hud.need_full_restore = 0;
        hud_session_render_frame(vmost_fd, frame, 1);
        tnow = now_ms();
    } else if (state_dirty || frame->content_hash != g_hud.last_hash) {
        hud_session_render_frame(vmost_fd, frame, 0);
        tnow = now_ms();
    } else if (tnow >= g_hud.last_refresh_ms &&
               (tnow - g_hud.last_refresh_ms) >= 12000ULL) {
        /* Gentle post-popup recovery (12s) including icon redraw in case OEM wiped without IsVisible=0 */
        hud_session_render_frame(vmost_fd, frame, 1);
        tnow = now_ms();
    }
    return tnow;
}

#ifndef HUD_BRIDGE_HOST_TEST
static void print_usage(const char *prog) {
    printf("Usage:\n"
           "  %s [--dev 0x0101] [--ascii] [--log /tmp/hud_bridge.log]\n"
           "  %s --test-lanes [--dev 0x0101] [--ascii] [street_text]\n",
           prog, prog);
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);
    signal(SIGSEGV, on_crash_sig);
    signal(SIGABRT, on_crash_sig);
    signal(SIGHUP, SIG_IGN);
    signal(SIGPIPE, SIG_IGN);

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_term_sig;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    uint16_t dev_override = 0;
    const char *log_path = NULL;
    int test_lanes = 0;
    const char *test_street = "HUD 车道引导测试";

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--dev") == 0 && i + 1 < argc) {
            dev_override = (uint16_t)strtoul(argv[++i], NULL, 16);
        } else if (strcmp(argv[i], "--ascii") == 0) {
            g_force_ascii = 1;
        } else if (strcmp(argv[i], "--log") == 0 && i + 1 < argc) {
            log_path = argv[++i];
        } else if (strcmp(argv[i], "--test-lanes") == 0) {
            test_lanes = 1;
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                test_street = argv[++i];
            }
        } else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            print_usage(argv[0]);
            return 0;
        }
    }

    if (log_path) {
        g_log_fp = fopen(log_path, "w");
        if (!test_lanes) {
            g_ev_fp = fopen("/tmp/hud_bridge_events.log", "w");
        }
    }

    LogDefaultDomainSet("hud_bridge");
    LogSetDLTApplicationID("HUDB", "CarPlay HUD Bridge");

    int sock_fd = -1;
    if (!test_lanes) {
        bind_log_sockets();
        sock_fd = bind_rgd_socket();
        if (sock_fd < 0) {
            close_log_sockets();
            return 1;
        }
        bridge_log("Listening on %s (v=0.13.16, ascii=%d, log_stream=%s)",
                   CARPLAY_RGD_SOCK_PATH, g_force_ascii,
                   (g_log_stream_listen_fd >= 0) ? HUD_LOG_STREAM_SOCK_PATH : "off");
    }

    int rc = vmostConnect(on_most_msg, NULL, 0);
    if (rc != 0) {
        bridge_log("vmostConnect failed: %d (%s)", rc, vmostErrToString(rc));
        if (sock_fd >= 0) {
            close(sock_fd);
            unlink(CARPLAY_RGD_SOCK_PATH);
        }
        return 1;
    }
    vmostRegisterToEventsExt(on_net_event);
    int vmost_fd = -1;
    vmostFileDescriptorGet(&vmost_fd);
    bridge_log("Connected to vmostd: fd=%d", vmost_fd);

    if (test_lanes) {
        if (g_force_ascii && strcmp(test_street, "HUD 车道引导测试") == 0) {
            test_street = "Lane Test";
        }
        if (hud_session_open(vmost_fd, dev_override) == 0) {
            HudRenderFrame frame;
            hud_render_build_test_frame(g_icon_w, g_icon_h, g_lane_w, g_lane_h, test_street, &frame);
            bridge_log("Drawing test-lanes frame: icon_polys=%u lane_polys=%u street='%s'",
                       (unsigned)frame.icon_poly_count, (unsigned)frame.lane_poly_count, frame.street_text);
            hud_session_render_frame(vmost_fd, &frame, 1);
            pump_until(vmost_fd, 8000, NULL);
            hud_session_close(vmost_fd);
        }
        vmostDisconnect();
        if (g_log_fp) fclose(g_log_fp);
        return 0;
    }

    RgdState st;
    rgd_state_init(&st);
    uint64_t next_retry_ms = 0;
    uint64_t last_rgd_log_ms = 0;
    uint32_t rx5201_cnt = 0, rx5202_cnt = 0, rx5204_cnt = 0;
    uint8_t  prev_log_rs = 0xFF, prev_log_supp = 0xFF, prev_log_lane_show = 0xFF;
    uint16_t prev_log_man_idx = 0xFFFF;
    uint32_t prev_log_5204 = 0;
    uint8_t  prev_ev_rs = 0xFF, prev_ev_type = 0xFF, prev_ev_lane = 0xFF;
    uint16_t prev_ev_man_idx = 0xFFFF;
    char     prev_ev_street[HUD_STR_MAX] = { 0 };

    int unexpected_exit = 0;
    while (g_running) {
        struct pollfd pfds[4];
        nfds_t nfds = 0;
        int idx_rgd = -1, idx_vmost = -1, idx_log_srv = -1, idx_log_in = -1;

        idx_rgd = (int)nfds;
        pfds[nfds].fd = sock_fd;
        pfds[nfds].events = POLLIN;
        pfds[nfds].revents = 0;
        nfds++;

        if (vmost_fd >= 0) {
            idx_vmost = (int)nfds;
            pfds[nfds].fd = vmost_fd;
            pfds[nfds].events = POLLIN;
            pfds[nfds].revents = 0;
            nfds++;
        }
        if (g_log_stream_listen_fd >= 0) {
            idx_log_srv = (int)nfds;
            pfds[nfds].fd = g_log_stream_listen_fd;
            pfds[nfds].events = POLLIN;
            pfds[nfds].revents = 0;
            nfds++;
        }
        if (g_log_ingest_fd >= 0) {
            idx_log_in = (int)nfds;
            pfds[nfds].fd = g_log_ingest_fd;
            pfds[nfds].events = POLLIN;
            pfds[nfds].revents = 0;
            nfds++;
        }

        g_stage = "main_poll";
        int prc = poll(pfds, nfds, 100);
        if (prc < 0 && errno != EINTR) {
            unexpected_exit = 1;
            break;
        }

        if (prc > 0 && idx_log_srv >= 0 && (pfds[idx_log_srv].revents & POLLIN)) {
            log_stream_accept_clients();
        }
        if (prc > 0 && idx_log_in >= 0 && (pfds[idx_log_in].revents & POLLIN)) {
            log_ingest_drain();
        }

        uint64_t tnow = now_ms();
        int state_dirty = 0;

        if (prc > 0 && idx_rgd >= 0 && (pfds[idx_rgd].revents & POLLIN)) {
            uint8_t buf[4096];
            for (int burst = 0; burst < 32; burst++) {
                ssize_t n = recv(sock_fd, buf, sizeof(buf), MSG_DONTWAIT);
                if (n <= 0) break;
                if (n >= 6 && buf[0] == 0x40 && buf[1] == 0x40) {
                    uint16_t mid = ((uint16_t)buf[4] << 8) | buf[5];
                    if (mid == IAP2_MSG_ROUTE_GUIDANCE_UPDATE) rx5201_cnt++;
                    else if (mid == IAP2_MSG_ROUTE_GUIDANCE_MANEUVER) rx5202_cnt++;
                    else if (mid == IAP2_MSG_LANE_GUIDANCE_INFO) rx5204_cnt++;
                }
                if (rgd_state_ingest(&st, buf, (size_t)n, tnow)) {
                    state_dirty = 1;
                }
            }
        }

        if (state_dirty) {
            int changed = (st.route_state != prev_log_rs ||
                           st.source_supports_rg != prev_log_supp ||
                           st.man_current_idx != prev_log_man_idx ||
                           st.lane_guidance_showing != prev_log_lane_show ||
                           (rx5204_cnt != prev_log_5204 && (prev_log_5204 == 0 || rx5204_cnt - prev_log_5204 >= 10)));
            if (changed || (tnow - last_rgd_log_ms) >= 60000ULL) {
                bridge_log("[RGD] rs=%u supp=%u(%u) man=%u/%u lane=%u(idx=%u,has=%u) dist=%u rx=(%u,%u,%u)",
                           (unsigned)st.route_state, (unsigned)st.source_supports_rg,
                           (unsigned)st.has_source_supports_rg,
                           (unsigned)st.man_current_idx, (unsigned)st.man_count,
                           (unsigned)st.lane_guidance_showing, (unsigned)st.lane_guidance_idx,
                           (unsigned)st.has_lane_idx, (unsigned)st.dist_maneuver_m,
                           (unsigned)rx5201_cnt, (unsigned)rx5202_cnt, (unsigned)rx5204_cnt);
                prev_log_rs = st.route_state;
                prev_log_supp = st.source_supports_rg;
                prev_log_man_idx = st.man_current_idx;
                prev_log_lane_show = st.lane_guidance_showing;
                prev_log_5204 = rx5204_cnt;
                last_rgd_log_ms = tnow;
            }
        }

        if (idx_vmost >= 0 && prc > 0 && (pfds[idx_vmost].revents & POLLIN)) {
            if (vmostProcessMessages() != 0) {
                bridge_log("vmostProcessMessages error; closing HUD session");
                hud_session_close(vmost_fd);
                unexpected_exit = 1;
                break;
            }
            tnow = now_ms();
        }

        if (g_hud_error_seen && g_hud.open) {
            bridge_log("HUD ErrorAck seen; yielding 5s in case factory nav took 0x82/0x00");
            g_hud_error_seen = 0;
            g_factory_busy_until_ms = tnow + 5000ULL;
            hud_session_close(vmost_fd);
        }

        int should_show = rgd_state_should_show(&st, tnow);
        if (should_show && tnow < g_factory_busy_until_ms) {
            should_show = 0;
        }

        if (should_show) {
            if (!g_hud.open && tnow >= next_retry_ms) {
                if (hud_session_open(vmost_fd, dev_override) != 0) {
                    next_retry_ms = tnow + 3000ULL;
                }
            }
            if (g_hud.open) {
                HudRenderFrame frame;
                hud_render_build_frame(&st, tnow, g_icon_w, g_icon_h, g_lane_w, g_lane_h, &frame);
                if (frame.visible) {
                    if (st.route_state != prev_ev_rs || st.man_current_idx != prev_ev_man_idx ||
                        frame.man_type != prev_ev_type || frame.lane_visible != prev_ev_lane ||
                        strcmp(frame.street_text, prev_ev_street) != 0) {
                        event_log("FRAME rs=%u man=%u/%u type=%u ang=%d lane=%u(%u) dist='%s%s' street='%s' (len=%zu)",
                                  (unsigned)st.route_state, (unsigned)st.man_current_idx, (unsigned)st.man_count,
                                  (unsigned)frame.man_type, (int)frame.exit_angle,
                                  (unsigned)frame.lane_visible, (unsigned)frame.icon_poly_count,
                                  frame.dist_text, frame.unit_text, frame.street_text, strlen(frame.street_text));
                        prev_ev_rs = st.route_state;
                        prev_ev_man_idx = st.man_current_idx;
                        prev_ev_type = frame.man_type;
                        prev_ev_lane = frame.lane_visible;
                        snprintf(prev_ev_street, sizeof(prev_ev_street), "%s", frame.street_text);
                    }
                    tnow = hud_bridge_tick_active(vmost_fd, &frame, state_dirty, tnow);
                }
            }
        } else if (g_hud.open) {
            bridge_log("Guidance inactive (route_state=%u stopped=%u rx=(%u,%u,%u)); releasing HUD",
                       (unsigned)st.route_state, (unsigned)st.stopped_explicit,
                       (unsigned)rx5201_cnt, (unsigned)rx5202_cnt, (unsigned)rx5204_cnt);
            event_log("Guidance inactive (route_state=%u stopped=%u rx=(%u,%u,%u)); releasing HUD",
                      (unsigned)st.route_state, (unsigned)st.stopped_explicit,
                      (unsigned)rx5201_cnt, (unsigned)rx5202_cnt, (unsigned)rx5204_cnt);
            hud_session_close(vmost_fd);
        }
        log_ingest_drain();
        log_stream_accept_clients();
    }

    bridge_log("Shutting down hud_bridge (sig=%d unexpected=%d)...", (int)g_term_sig, unexpected_exit);
    hud_session_close(vmost_fd);
    vmostDisconnect();
    close(sock_fd);
    unlink(CARPLAY_RGD_SOCK_PATH);
    close_log_sockets();
    if (g_log_fp) fclose(g_log_fp);
    if (g_ev_fp) fclose(g_ev_fp);
    return unexpected_exit ? 1 : 0;
}
#endif /* HUD_BRIDGE_HOST_TEST */
