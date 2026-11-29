#define HUD_BRIDGE_HOST_TEST 1

#include "../include/hud_render.h"
#include "../include/iap2_rgd.h"
#include "../include/vmost_api.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint32_t total_msgs;
    uint32_t flushes;
    uint32_t is_visible_queries;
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
        if (msg->func_id == HUD_FUNC_IS_VISIBLE) {
            g_bus.is_visible_queries++;
        } else if (msg->func_id == HUD_FUNC_SET_VISIBILITY) {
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
    g_hud.is_vis_supported = 1;
    g_hud.last_vis_poll_ms = t_ms;
    g_hud.last_refresh_ms = t_ms;
    g_hud.last_keepalive_ms = t_ms;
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

static void inject_ext_create(uint16_t handle, uint16_t inst_id) {
    uint8_t data[4];
    put_be16(data, handle);
    put_be16(data + 2, inst_id);
    VMost_Msg_t m;
    memset(&m, 0, sizeof(m));
    m.fblock_id = HUD_FBLOCK_ID;
    m.inst_id = HUD_INST_ID;
    m.func_id = HUD_FUNC_CREATE_INSTANCE;
    m.op_type = 0x0D;
    m.data_len = 4;
    m.data = data;
    on_most_msg(&m, NULL);
}

static void inject_is_vis_reply(uint16_t inst_id, uint8_t vis) {
    uint8_t data[3];
    put_be16(data, inst_id);
    data[2] = vis;
    VMost_Msg_t m;
    memset(&m, 0, sizeof(m));
    m.fblock_id = HUD_FBLOCK_ID;
    m.inst_id = HUD_INST_ID;
    m.func_id = HUD_FUNC_IS_VISIBLE;
    m.op_type = 0x0D;
    m.data_len = 3;
    m.data = data;
    on_most_msg(&m, NULL);
}

int main(void) {
    /* Case 1: Clock skew/underflow guard on EXTERNAL CREATE + 15s recovery clears oem_preempted */
    setup_open_session(85000);
    HudRenderFrame f1 = make_frame(100, "500");
    g_test_now_ms = 85050;
    hud_bridge_tick_active(-1, &f1, 1, g_test_now_ms);
    assert(g_hud.last_hash == 100);
    uint32_t mut_after_init = display_mutations(&g_bus);
    assert(mut_after_init > 0);

    /* Simulate stale tnow (88234) passed in while on_most_msg stamps 88239 */
    uint64_t stale_tnow = 88234;
    g_test_now_ms = 88239;
    inject_ext_create(113, 0x000c);
    assert(g_hud.oem_preempted == 1);
    assert(g_hud.oem_preempt_since_ms == 88239);

    /* Must NOT underflow and trigger immediate restore */
    HudRenderFrame f2 = make_frame(101, "450");
    hud_bridge_tick_active(-1, &f2, 1, stale_tnow);
    assert(g_hud.oem_preempted == 1);
    assert(display_mutations(&g_bus) == mut_after_init);

    /* During 14s yield: 0x0205 queries run every 1s, zero display mutations */
    for (uint64_t t = 89239; t <= 102239; t += 1000) {
        g_test_now_ms = t;
        hud_bridge_tick_active(-1, &f2, 1, g_test_now_ms);
        assert(g_hud.oem_preempted == 1);
        assert(display_mutations(&g_bus) == mut_after_init);
    }
    assert(g_bus.is_visible_queries >= 13);

    /* At +15s with no 0x0205 reply: gentle restore runs ONCE and clears oem_preempted=0 */
    g_test_now_ms = 103239;
    hud_bridge_tick_active(-1, &f2, 0, g_test_now_ms);
    assert(g_hud.oem_preempted == 0);
    assert(g_hud.last_hash == 101);
    uint32_t mut_after_restore = display_mutations(&g_bus);
    assert(mut_after_restore > mut_after_init);

    /* Next 1s tick updates immediately (no longer locked at 15s intervals) */
    g_test_now_ms = 104239;
    HudRenderFrame f3 = make_frame(102, "400");
    hud_bridge_tick_active(-1, &f3, 1, g_test_now_ms);
    assert(g_hud.last_hash == 102);
    assert(display_mutations(&g_bus) > mut_after_restore);

    /* Case 2: When 0x0205 DOES reply with vis=0, strict yield holds past 15s until vis=1 */
    setup_open_session(1000);
    HudRenderFrame g1 = make_frame(200, "300");
    g_test_now_ms = 1050;
    hud_bridge_tick_active(-1, &g1, 1, g_test_now_ms);
    uint32_t g_mut0 = display_mutations(&g_bus);

    g_test_now_ms = 2000;
    inject_is_vis_reply(0x0001, 0);
    assert(g_hud.vis_poll_ever_replied == 1);
    assert(g_hud.oem_preempted == 1);

    g_test_now_ms = 18000;
    HudRenderFrame g2 = make_frame(201, "250");
    hud_bridge_tick_active(-1, &g2, 1, g_test_now_ms);
    assert(g_hud.oem_preempted == 1);
    assert(display_mutations(&g_bus) == g_mut0);

    g_test_now_ms = 19000;
    inject_is_vis_reply(0x0001, 1);
    assert(g_hud.oem_preempted == 0);
    assert(g_hud.need_full_restore == 1);
    hud_bridge_tick_active(-1, &g2, 0, g_test_now_ms);
    assert(g_hud.need_full_restore == 0);
    assert(g_hud.last_hash == 201);
    assert(display_mutations(&g_bus) > g_mut0);

    printf("test_hud_bridge: ALL TESTS PASSED (queries=%u)\n", g_bus.is_visible_queries);
    return 0;
}
