#define HUD_BRIDGE_HOST_TEST 1

#include "../include/hud_oem_obs.h"
#include "../include/hud_render.h"
#include "../include/iap2_rgd.h"
#include "../include/vmost_api.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint32_t total_msgs;
    uint32_t flushes;
    uint32_t set_vis_mutations;
    uint32_t text_mutations;
    uint32_t poly_mutations;
    uint32_t circle_mutations;
    uint32_t remove_all_mutations;
    uint16_t last_text_inst;
} MockBusStats;

static MockBusStats g_bus;

int vmostConnect(VMost_MsgReceivedCb msg_cb, void *user_data, uint8_t use_glib_mainloop) {
    (void)msg_cb; (void)user_data; (void)use_glib_mainloop;
    return 0;
}
int vmostDisconnect(void) { return 0; }
int vmostFileDescriptorGet(int *fd_out) { if (fd_out) *fd_out = -1; return 0; }
int vmostProcessMessages(void) { return 0; }
int vmostOwnAddrGet(uint16_t *addr_out) { if (addr_out) *addr_out = 0x0100; return 0; }
int vmostMPRGet(uint8_t *mpr_out) { if (mpr_out) *mpr_out = 1; return 0; }
int vmostGetNetworkMasterConfigurationStatus(uint32_t *status_out) { if (status_out) *status_out = 1; return 0; }
int vmostRegisterToEvents(VMost_NetEventCb cb) { (void)cb; return 0; }
int vmostRegisterToEventsExt(VMost_NetEventCbExt cb) { (void)cb; return 0; }
int vmostFblockShadowRegister(uint8_t fblock_id, uint8_t inst_id) { (void)fblock_id; (void)inst_id; return 0; }
int vmostFblockShadowDeregister(uint8_t fblock_id, uint8_t inst_id) { (void)fblock_id; (void)inst_id; return 0; }
int vmostGetRegisteredFblocks(VMost_FBlock_Registration_t *arr, uint32_t *count) {
    (void)arr; if (count) *count = 0; return 0;
}
int vmostGetRegisteredFblockShadows(VMost_FBlock_Registration_t *arr, uint32_t *count) {
    (void)arr; if (count) *count = 0; return 0;
}
const char *vmostErrToString(int err) { (void)err; return "OK"; }
char *vmostMessageToString(const VMost_Msg_t *msg) { (void)msg; return (char *)""; }
int LogDefaultDomainSet(const char *domain) { (void)domain; return 0; }
int LogSetDLTApplicationID(const char *app_id, const char *desc) { (void)app_id; (void)desc; return 0; }

int vmostMostMsgSend(VMost_Msg_t *msg) {
    if (!msg) return -1;
    g_bus.total_msgs++;
    if (msg->fblock_id == HUD_FBLOCK_ID) {
        if (msg->func_id == HUD_FUNC_SET_VISIBILITY) {
            g_bus.set_vis_mutations++;
        } else if (msg->func_id == HUD_FUNC_TEXTAREA_SET_TEXT) {
            g_bus.text_mutations++;
            if (msg->data && msg->data_len >= 2) {
                g_bus.last_text_inst = ((uint16_t)msg->data[0] << 8) | msg->data[1];
            }
        } else if (msg->func_id == HUD_FUNC_IMAGE_ADD_POLYGON) {
            g_bus.poly_mutations++;
        } else if (msg->func_id == HUD_FUNC_IMAGE_ADD_CIRCLE) {
            g_bus.circle_mutations++;
        } else if (msg->func_id == HUD_FUNC_IMAGE_REMOVE_ALL_ITEMS) {
            g_bus.remove_all_mutations++;
        }
    }
    return 0;
}

int vmostMostPacketizerFlush(uint16_t tgt_addr, uint8_t fblock_id, uint8_t inst_id, uint16_t func_id, uint32_t op_type) {
    (void)tgt_addr; (void)fblock_id; (void)inst_id; (void)func_id; (void)op_type;
    g_bus.flushes++;
    return 0;
}

#include <sys/socket.h>
#ifndef SOCK_NONBLOCK
#define SOCK_NONBLOCK 0
#endif

#include "../src/hud_bridge.c"

static uint32_t display_mutations(const MockBusStats *b) {
    return b->set_vis_mutations + b->text_mutations + b->poly_mutations +
           b->circle_mutations + b->remove_all_mutations;
}

static void setup_open_session(uint64_t t_ms) {
    memset(&g_hud, 0, sizeof(g_hud));
    memset(&g_bus, 0, sizeof(g_bus));
    g_test_now_ms = t_ms;
    g_hud.open = 1;
    g_hud.dev = 0x0101;
    g_hud.frame_id = 0x0001;
    g_hud.dist_id = 0x0003;
    g_hud.unit_id = 0x0004;
    g_hud.street_id = 0x0002;
    g_hud.icon1_id = 0x0005;
    g_hud.icon2_id = 0x0006;
    g_hud.icon_front = 0x0005;
    g_hud_opening = 0;
}

static HudRenderFrame make_frame(uint32_t hash, const char *dist) {
    HudRenderFrame f;
    memset(&f, 0, sizeof(f));
    f.visible = 1;
    f.content_hash = hash;
    f.icon_hash = 0x1111u;
    f.lane_hash = 0x2222u;
    snprintf(f.dist_text, sizeof(f.dist_text), "%s", dist);
    snprintf(f.unit_text, sizeof(f.unit_text), "m");
    snprintf(f.street_text, sizeof(f.street_text), "坂李大道");
    f.icon_poly_count = 1;
    f.icon_polys[0].kind = HUD_CMD_POLYGON;
    f.icon_polys[0].color = HUD_COLOR_WHITE;
    f.icon_polys[0].line_width = 1;
    f.icon_polys[0].fill_mode = 3;
    f.icon_polys[0].fill_color = HUD_COLOR_WHITE;
    f.icon_polys[0].poly_mode = HUD_POLY_FILL;
    f.icon_polys[0].num_pts = 3;
    f.icon_polys[0].xy[0] = 60; f.icon_polys[0].xy[1] = 10;
    f.icon_polys[0].xy[2] = 70; f.icon_polys[0].xy[3] = 30;
    f.icon_polys[0].xy[4] = 50; f.icon_polys[0].xy[5] = 30;
    return f;
}

static void test_stream_only(void) {
    int out[2], phone[2];
    assert(pipe(out) == 0 && socketpair(AF_UNIX, SOCK_STREAM, 0, phone) == 0);
    fflush(stdout);
    int saved = dup(STDOUT_FILENO);
    assert(saved >= 0 && dup2(out[1], STDOUT_FILENO) >= 0);
    close(out[1]);
    bridge_log("offline");
    assert(g_log_ring_len > 0);
    g_log_clients[0] = phone[0];
    bridge_log("online");
    event_log("example");
    close(phone[0]);
    g_log_clients[0] = -1;
    char bytes[512] = {0};
    assert(recv(phone[1], bytes, sizeof(bytes) - 1, MSG_WAITALL) > 0);
    close(phone[1]);
    assert(strstr(bytes, "[BRIDGE]") && strstr(bytes, "online") && strstr(bytes, "[EVENT]") && strstr(bytes, "example"));
    fflush(stdout);
    assert(dup2(saved, STDOUT_FILENO) >= 0);
    close(saved);
    assert(read(out[0], bytes, sizeof(bytes)) == 0);
    close(out[0]);
}

int main(void) {
    test_stream_only();

    /* Case 1: Initial render, delta-only distance tick, and zero idle forced redraws */
    memset(&g_oem, 0, sizeof(g_oem));
    g_oem.obs_fd = -1;
    setup_open_session(1000);

    HudRenderFrame f1 = make_frame(100, "500");
    hud_bridge_tick_active(-1, &f1, 1, 1050);
    assert(g_hud.last_hash == 100);
    assert(strcmp(g_hud.last_dist, "500") == 0);
    uint32_t after_init = display_mutations(&g_bus);

    /* Distance tick sends ONLY dist text (no SetVisibility spam, no icon redraw) */
    HudRenderFrame f2 = make_frame(101, "450");
    uint32_t vis_before = g_bus.set_vis_mutations;
    hud_bridge_tick_active(-1, &f2, 1, 2050);
    assert(g_bus.set_vis_mutations == vis_before);
    assert(display_mutations(&g_bus) == after_init + 1);
    assert(strcmp(g_hud.last_dist, "450") == 0);

    /* 60 seconds idle -> ZERO forced redraws */
    uint32_t after_delta = display_mutations(&g_bus);
    for (uint64_t t = 3000; t <= 63000; t += 3000) {
        g_test_now_ms = t;
        hud_bridge_tick_active(-1, &f2, 0, t);
    }
    assert(display_mutations(&g_bus) == after_delta);

    /* Case 2: apnl6 TopFrame2 speed-camera yield, hold, swap, and exact clearance */
    HudOemEvent ev;
    memset(&ev, 0, sizeof(ev));
    ev.magic[0] = HUD_OEM_MAGIC_0;
    ev.magic[1] = HUD_OEM_MAGIC_1;
    ev.kind = HUD_OEM_EV_SET_VIS;
    ev.val = 1;
    ev.func_id = HUD_FUNC_SET_VISIBILITY;
    ev.obj_inst = 0x0042;
    ev.op_type = VMOST_OP_START_RESULT;
    hud_oem_handle_event(-1, &ev);
    assert(hud_oem_is_active() == 1);
    assert(display_mutations(&g_bus) == after_delta + 1); /* single frame_id hide */
    uint32_t after_yield = display_mutations(&g_bus);

    /* Guidance changes + 30s pass while OEM TopFrame2 is active -> ZERO mutations */
    HudRenderFrame f3 = make_frame(102, "120");
    for (uint64_t t = 65000; t <= 95000; t += 2000) {
        g_test_now_ms = t;
        hud_bridge_tick_active(-1, &f3, 1, t);
    }
    assert(display_mutations(&g_bus) == after_yield);

    /* Unrelated vis=0 (0x0099) must NOT clear hold */
    ev.obj_inst = 0x0099;
    ev.val = 0;
    hud_oem_handle_event(-1, &ev);
    assert(hud_oem_is_active() == 1);
    hud_bridge_tick_active(-1, &f3, 1, 96000);
    assert(display_mutations(&g_bus) == after_yield);

    /* 0x020E swap 0x0042 -> 0x0043, then vis=0 on 0x0043 -> clears hold & restores latest frame once */
    ev.kind = HUD_OEM_EV_SWITCH_VIS;
    ev.obj_inst = 0x0042;
    ev.extra_inst = 0x0043;
    hud_oem_handle_event(-1, &ev);
    assert(hud_oem_is_active() == 1);

    ev.kind = HUD_OEM_EV_SET_VIS;
    ev.obj_inst = 0x0043;
    ev.extra_inst = 0;
    ev.val = 0;
    hud_oem_handle_event(-1, &ev);
    assert(hud_oem_is_active() == 0);
    assert(g_hud.need_full_restore == 1);

    hud_bridge_tick_active(-1, &f3, 0, 97000);
    assert(display_mutations(&g_bus) > after_yield);
    assert(strcmp(g_hud.last_dist, "120") == 0);

    /* Case 3: OEM hold survives session close, and 0x0203 release clears it */
    ev.kind = HUD_OEM_EV_SET_VIS;
    ev.obj_inst = 0x0050;
    ev.val = 1;
    hud_oem_handle_event(-1, &ev);
    assert(hud_oem_is_active() == 1);
    hud_session_close(-1);
    assert(g_hud.open == 0);
    assert(hud_oem_is_active() == 1);

    ev.kind = HUD_OEM_EV_RELEASE;
    ev.obj_inst = 0x0050;
    ev.val = 0;
    hud_oem_handle_event(-1, &ev);
    assert(hud_oem_is_active() == 0);

    /* Case 4: Unrelated FBlock messages do not pollute log ring */
    size_t before_unrelated = g_log_ring_head;
    uint8_t spy_payload[4] = { 0x11, 0x22, 0x33, 0x44 };
    VMost_Msg_t spy_m;
    memset(&spy_m, 0, sizeof(spy_m));
    spy_m.fblock_id = 0xF1;
    spy_m.inst_id = 0x10;
    spy_m.func_id = 0x0401;
    spy_m.op_type = VMOST_OP_STATUS;
    spy_m.data_len = 4;
    spy_m.data = spy_payload;
    for (int i = 0; i < 8; i++) {
        on_most_msg(&spy_m, NULL);
    }
    assert(g_log_ring_head == before_unrelated);

    printf("test_hud_bridge: ALL TESTS PASSED\n");
    return 0;
}
