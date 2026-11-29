#include "hud_render.h"
#include "iap2_rgd.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static size_t build_msg(uint8_t *out, uint16_t msg_id, const uint8_t *tlvs, size_t tlvs_len) {
    out[0] = 0x40;
    out[1] = 0x40;
    iap2_put_be16(out + 2, (uint16_t)(6 + tlvs_len));
    iap2_put_be16(out + 4, msg_id);
    if (tlvs_len > 0) memcpy(out + 6, tlvs, tlvs_len);
    return 6 + tlvs_len;
}

static size_t add_tlv(uint8_t *p, uint16_t id, const uint8_t *val, uint16_t len) {
    iap2_put_be16(p, (uint16_t)(4 + len));
    iap2_put_be16(p + 2, id);
    if (len > 0) memcpy(p + 4, val, len);
    return 4 + len;
}

static size_t add_u8(uint8_t *p, uint16_t id, uint8_t v) {
    return add_tlv(p, id, &v, 1);
}

static size_t add_u16(uint8_t *p, uint16_t id, uint16_t v) {
    uint8_t b[2];
    iap2_put_be16(b, v);
    return add_tlv(p, id, b, 2);
}

static size_t add_u32(uint8_t *p, uint16_t id, uint32_t v) {
    uint8_t b[4];
    b[0] = (uint8_t)(v >> 24);
    b[1] = (uint8_t)(v >> 16);
    b[2] = (uint8_t)(v >> 8);
    b[3] = (uint8_t)(v & 0xFF);
    return add_tlv(p, id, b, 4);
}

static size_t add_str(uint8_t *p, uint16_t id, const char *s) {
    return add_tlv(p, id, (const uint8_t *)s, (uint16_t)(strlen(s) + 1));
}

static void assert_polys_in_bounds(const HudPolygonCmd *polys, uint8_t n, uint16_t w, uint16_t h) {
    for (uint8_t i = 0; i < n; i++) {
        assert(polys[i].color == HUD_COLOR_WHITE || polys[i].color == HUD_COLOR_DIM);
        if (polys[i].kind == HUD_CMD_CIRCLE) {
            assert(polys[i].circle_type >= HUD_CIRCLE_FULL && polys[i].circle_type <= HUD_CIRCLE_ARC);
            assert(polys[i].cx >= 1 && polys[i].cx < w);
            assert(polys[i].cy >= 1 && polys[i].cy < h);
            assert(polys[i].radius >= 1);
            assert(polys[i].line_width >= 1);
            assert(polys[i].start_01deg < 3600u && polys[i].end_01deg < 3600u);
        } else {
            assert(polys[i].num_pts >= 3 && polys[i].num_pts <= HUD_MAX_POLY_PTS);
            assert(polys[i].poly_mode == HUD_POLY_FILL);
            for (uint8_t k = 0; k < polys[i].num_pts; k++) {
                assert(polys[i].xy[k * 2] >= 1 && polys[i].xy[k * 2] < w);
                assert(polys[i].xy[k * 2 + 1] >= 1 && polys[i].xy[k * 2 + 1] < h);
                uint8_t nxt = (uint8_t)((k + 1) % polys[i].num_pts);
                assert(!(polys[i].xy[k * 2] == polys[i].xy[nxt * 2] &&
                         polys[i].xy[k * 2 + 1] == polys[i].xy[nxt * 2 + 1]));
            }
        }
    }
}

int main(void) {
    RgdState st;
    rgd_state_init(&st);

    /* 1. Feed 0x5202 maneuver (left turn onto 中关村大街 with straight + left junction arms) */
    uint8_t tlvs[512];
    size_t t = 0;
    t += add_u16(tlvs + t, IAP2_RGM_INDEX, 1);
    t += add_u8(tlvs + t, IAP2_RGM_MANEUVER_TYPE, 1); /* LEFT_TURN */
    t += add_str(tlvs + t, IAP2_RGM_AFTER_MANEUVER_ROAD_NAME, "中关村大街");
    t += add_u8(tlvs + t, IAP2_RGM_JUNCTION_TYPE, 0);
    t += add_u16(tlvs + t, IAP2_RGM_JUNCTION_ELEMENT_ANGLE, 0);
    t += add_u16(tlvs + t, IAP2_RGM_JUNCTION_ELEMENT_ANGLE, (uint16_t)(-90));
    t += add_u16(tlvs + t, IAP2_RGM_JUNCTION_ELEMENT_EXIT_ANGLE, (uint16_t)(-90));

    uint8_t pkt[600];
    size_t n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_MANEUVER, tlvs, t);
    assert(rgd_state_ingest(&st, pkt, n, 1000) == 1);

    /* 2. Feed 0x5204 lane guidance (3 lanes: pos=0 left preferred, pos=1 straight+left good, pos=2 straight not good) */
    uint8_t lg_tlvs[512];
    size_t lt = 0;
    lt += add_u16(lg_tlvs + lt, IAP2_LGI_INDEX, 5);

    uint8_t g0[64]; size_t g0l = 0;
    g0l += add_u16(g0 + g0l, IAP2_LANE_POSITION, 0);
    g0l += add_u8(g0 + g0l, IAP2_LANE_STATUS, 2);
    g0l += add_u16(g0 + g0l, IAP2_LANE_ANGLE, (uint16_t)(-90));
    g0l += add_u16(g0 + g0l, IAP2_LANE_HIGHLIGHTED_ANGLE, (uint16_t)(-90));
    lt += add_tlv(lg_tlvs + lt, IAP2_LGI_LANE_INFO_GROUP, g0, (uint16_t)g0l);

    uint8_t g1[64]; size_t g1l = 0;
    g1l += add_u16(g1 + g1l, IAP2_LANE_POSITION, 1);
    g1l += add_u8(g1 + g1l, IAP2_LANE_STATUS, 1);
    g1l += add_u16(g1 + g1l, IAP2_LANE_ANGLE, (uint16_t)(-90));
    g1l += add_u16(g1 + g1l, IAP2_LANE_ANGLE, 0);
    g1l += add_u16(g1 + g1l, IAP2_LANE_HIGHLIGHTED_ANGLE, (uint16_t)(-90));
    lt += add_tlv(lg_tlvs + lt, IAP2_LGI_LANE_INFO_GROUP, g1, (uint16_t)g1l);

    uint8_t g2[64]; size_t g2l = 0;
    g2l += add_u16(g2 + g2l, IAP2_LANE_POSITION, 2);
    g2l += add_u8(g2 + g2l, IAP2_LANE_STATUS, 0);
    g2l += add_u16(g2 + g2l, IAP2_LANE_ANGLE, 0);
    lt += add_tlv(lg_tlvs + lt, IAP2_LGI_LANE_INFO_GROUP, g2, (uint16_t)g2l);

    n = build_msg(pkt, IAP2_MSG_LANE_GUIDANCE_INFO, lg_tlvs, lt);
    assert(rgd_state_ingest(&st, pkt, n, 1010) == 1);

    /* 3. Feed 0x5201 RouteGuidanceUpdate activating maneuver #1 and lane #5 */
    t = 0;
    t += add_u8(tlvs + t, IAP2_RGU_STATE, 1);
    t += add_u32(tlvs + t, IAP2_RGU_DIST_TO_NEXT_MANEUVER, 1450);
    t += add_u8(tlvs + t, IAP2_RGU_DIST_TO_NEXT_MANEUVER_UNITS, 2);
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_CURRENT_LIST, 1);
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_COUNT, 4);
    t += add_u16(tlvs + t, IAP2_RGU_LANE_GUIDANCE_INDEX, 5);
    t += add_u8(tlvs + t, IAP2_RGU_LANE_GUIDANCE_SHOWING, 1);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    assert(rgd_state_ingest(&st, pkt, n, 1020) == 1);

    HudRenderFrame frame;
    hud_render_build_frame(&st, 1020, 120, 72, 184, 17, &frame);
    assert(frame.visible == 1);
    assert(frame.lane_visible == 1);
    assert(strcmp(frame.dist_text, "1.5") == 0);
    assert(strcmp(frame.unit_text, "km") == 0);
    assert(strcmp(frame.street_text, "中关村大街") == 0);
    /* Lane guidance is composited in top 27px of GuidingIcon (120x72), arrow scaled/lowered below */
    assert(frame.lane_poly_count == 0);
    assert(frame.icon_poly_count >= 12);
    assert_polys_in_bounds(frame.icon_polys, frame.icon_poly_count, 120, 72);

    /* Verify both white (recommended) and dim (non-recommended) lane polygons exist in top 27px,
     * and the scaled maneuver arrow sits below y=27 */
    int has_white_lane = 0, has_dim_lane = 0, has_lowered_arrow = 0;
    for (uint8_t i = 0; i < frame.icon_poly_count; i++) {
        uint16_t max_y = 0, min_y = 999;
        if (frame.icon_polys[i].kind == HUD_CMD_CIRCLE) {
            min_y = max_y = frame.icon_polys[i].cy;
        } else {
            for (uint8_t k = 0; k < frame.icon_polys[i].num_pts; k++) {
                if (frame.icon_polys[i].xy[k * 2 + 1] < min_y) min_y = frame.icon_polys[i].xy[k * 2 + 1];
                if (frame.icon_polys[i].xy[k * 2 + 1] > max_y) max_y = frame.icon_polys[i].xy[k * 2 + 1];
            }
        }
        if (max_y <= 27) {
            if (frame.icon_polys[i].color == HUD_COLOR_WHITE) has_white_lane = 1;
            if (frame.icon_polys[i].color == HUD_COLOR_DIM) has_dim_lane = 1;
        }
        if (min_y >= 28 && frame.icon_polys[i].color == HUD_COLOR_WHITE) {
            has_lowered_arrow = 1;
        }
    }
    assert(has_white_lane && has_dim_lane && has_lowered_arrow);

    /* 4. Reroute debounce: transient state=0 within 2500ms keeps visible */
    t = 0;
    t += add_u8(tlvs + t, IAP2_RGU_STATE, 0);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    assert(rgd_state_ingest(&st, pkt, n, 1200) == 1);
    assert(rgd_state_should_show(&st, 1200) == 1);
    assert(rgd_state_should_show(&st, 2500) == 1);
    assert(rgd_state_should_show(&st, 3600) == 0);

    /* 5. Re-activate then test 0x5203 StopRouteGuidance clears immediately */
    t = 0;
    t += add_u8(tlvs + t, IAP2_RGU_STATE, 6);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    rgd_state_ingest(&st, pkt, n, 2000);
    assert(rgd_state_should_show(&st, 2000) == 1);

    n = build_msg(pkt, IAP2_MSG_STOP_ROUTE_GUIDANCE, NULL, 0);
    rgd_state_ingest(&st, pkt, n, 2050);
    assert(rgd_state_should_show(&st, 2050) == 0);

    /* 6. Test roundabout exit + test_frame builder */
    t = 0;
    t += add_u16(tlvs + t, IAP2_RGM_INDEX, 2);
    t += add_u8(tlvs + t, IAP2_RGM_MANEUVER_TYPE, 29); /* ROUNDABOUT_EXIT_2 */
    t += add_u8(tlvs + t, IAP2_RGM_JUNCTION_TYPE, 1);
    t += add_u16(tlvs + t, IAP2_RGM_JUNCTION_ELEMENT_ANGLE, 90);
    t += add_u16(tlvs + t, IAP2_RGM_JUNCTION_ELEMENT_ANGLE, 0);
    t += add_u16(tlvs + t, IAP2_RGM_JUNCTION_ELEMENT_EXIT_ANGLE, 0);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_MANEUVER, tlvs, t);
    rgd_state_ingest(&st, pkt, n, 2100);

    t = 0;
    t += add_u8(tlvs + t, IAP2_RGU_STATE, 1);
    t += add_u32(tlvs + t, IAP2_RGU_DIST_TO_NEXT_MANEUVER, 275);
    t += add_u8(tlvs + t, IAP2_RGU_DIST_TO_NEXT_MANEUVER_UNITS, 2);
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_CURRENT_LIST, 2);
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_COUNT, 3);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    rgd_state_ingest(&st, pkt, n, 2110);

    hud_render_build_frame(&st, 2110, 120, 72, 184, 17, &frame);
    assert(frame.visible == 1);
    assert(strcmp(frame.dist_text, "300") == 0);
    assert(strcmp(frame.unit_text, "m") == 0);
    assert(frame.icon_poly_count >= 5);
    assert_polys_in_bounds(frame.icon_polys, frame.icon_poly_count, 120, 72);

    /* 6b. Test U-turn, Sharp Right (135 deg), and early small-angle roundabout exit */
    t = 0;
    t += add_u16(tlvs + t, IAP2_RGM_INDEX, 3);
    t += add_u8(tlvs + t, IAP2_RGM_MANEUVER_TYPE, 4); /* U_TURN */
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_MANEUVER, tlvs, t);
    rgd_state_ingest(&st, pkt, n, 2120);
    t = 0; t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_CURRENT_LIST, 3);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    rgd_state_ingest(&st, pkt, n, 2125);
    hud_render_build_frame(&st, 2125, 120, 72, 184, 17, &frame);
    assert(frame.icon_poly_count == 5);
    assert_polys_in_bounds(frame.icon_polys, frame.icon_poly_count, 120, 72);
    int uturn_has_arc = 0;
    for (uint8_t i = 0; i < frame.icon_poly_count; i++) {
        if (frame.icon_polys[i].kind == HUD_CMD_CIRCLE && frame.icon_polys[i].circle_type == HUD_CIRCLE_ARC) {
            uturn_has_arc = 1;
        }
    }
    assert(uturn_has_arc);

    t = 0;
    t += add_u16(tlvs + t, IAP2_RGM_INDEX, 4);
    t += add_u8(tlvs + t, IAP2_RGM_MANEUVER_TYPE, 48); /* SHARP_RIGHT_TURN */
    t += add_u16(tlvs + t, IAP2_RGM_JUNCTION_ELEMENT_EXIT_ANGLE, 135);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_MANEUVER, tlvs, t);
    rgd_state_ingest(&st, pkt, n, 2130);
    t = 0; t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_CURRENT_LIST, 4);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    rgd_state_ingest(&st, pkt, n, 2135);
    hud_render_build_frame(&st, 2135, 120, 72, 184, 17, &frame);
    assert(frame.icon_poly_count >= 3);
    assert_polys_in_bounds(frame.icon_polys, frame.icon_poly_count, 120, 72);

    /* Multi-road 6-way intersection */
    t = 0;
    t += add_u16(tlvs + t, IAP2_RGM_INDEX, 6);
    t += add_u8(tlvs + t, IAP2_RGM_MANEUVER_TYPE, 14); /* SLIGHT_RIGHT */
    t += add_u16(tlvs + t, IAP2_RGM_JUNCTION_ELEMENT_EXIT_ANGLE, 45);
    uint8_t j6[12];
    iap2_put_be16(j6 + 0, (uint16_t)(int16_t)-180);
    iap2_put_be16(j6 + 2, (uint16_t)(int16_t)-110);
    iap2_put_be16(j6 + 4, (uint16_t)(int16_t)-45);
    iap2_put_be16(j6 + 6, 0);
    iap2_put_be16(j6 + 8, 45);
    iap2_put_be16(j6 + 10, 110);
    t += add_tlv(tlvs + t, IAP2_RGM_JUNCTION_ELEMENT_ANGLE, j6, sizeof(j6));
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_MANEUVER, tlvs, t);
    rgd_state_ingest(&st, pkt, n, 2136);
    t = 0; t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_CURRENT_LIST, 6);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    rgd_state_ingest(&st, pkt, n, 2137);
    hud_render_build_frame(&st, 2137, 120, 72, 184, 17, &frame);
    assert(frame.icon_poly_count >= 7);
    assert_polys_in_bounds(frame.icon_polys, frame.icon_poly_count, 120, 72);

    t = 0;
    t += add_u16(tlvs + t, IAP2_RGM_INDEX, 5);
    t += add_u8(tlvs + t, IAP2_RGM_MANEUVER_TYPE, 28); /* ROUNDABOUT_EXIT_1 */
    t += add_u8(tlvs + t, IAP2_RGM_JUNCTION_TYPE, 1);
    t += add_u16(tlvs + t, IAP2_RGM_JUNCTION_ELEMENT_EXIT_ANGLE, 155); /* sweep = 25 deg */
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_MANEUVER, tlvs, t);
    rgd_state_ingest(&st, pkt, n, 2140);
    t = 0; t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_CURRENT_LIST, 5);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    rgd_state_ingest(&st, pkt, n, 2145);
    hud_render_build_frame(&st, 2145, 120, 72, 184, 17, &frame);
    assert(frame.icon_poly_count >= 4);
    assert_polys_in_bounds(frame.icon_polys, frame.icon_poly_count, 120, 72);

    hud_render_build_test_frame(120, 72, 184, 17, "长安街", &frame);
    assert(frame.visible == 1 && frame.lane_visible == 1);
    assert(frame.lane_poly_count == 0);
    assert_polys_in_bounds(frame.icon_polys, frame.icon_poly_count, 120, 72);
    int lane_has_arc = 0;
    for (uint8_t i = 0; i < frame.icon_poly_count; i++) {
        if (frame.icon_polys[i].kind == HUD_CMD_CIRCLE && frame.icon_polys[i].circle_type == HUD_CIRCLE_ARC &&
            frame.icon_polys[i].cy <= 27) {
            lane_has_arc = 1;
        }
    }
    assert(lane_has_arc);

    /* Overflow (>5 in 120px) lanes should show 0x021E filled ellipsis dots inside top 27px */
    RgdState st_ov;
    rgd_state_init(&st_ov);
    st_ov.route_state = 1;
    st_ov.ever_active = 1;
    st_ov.last_active_ms = 1000;
    st_ov.has_man_current = 1;
    st_ov.man_current_idx = 0;
    st_ov.man_count = 1;
    st_ov.maneuvers[0].valid = 1;
    st_ov.maneuvers[0].index = 0;
    st_ov.maneuvers[0].type = 3;
    st_ov.lane_guidance_showing = 1;
    st_ov.has_lane_idx = 1;
    st_ov.lane_guidance_idx = 0;
    st_ov.lane_events[0].valid = 1;
    st_ov.lane_events[0].index = 0;
    st_ov.lane_events[0].lane_count = 9;
    for (int li = 0; li < 9; li++) {
        st_ov.lane_events[0].lanes[li].position = (uint16_t)li;
        st_ov.lane_events[0].lanes[li].status = (li == 4) ? 2 : 0;
        st_ov.lane_events[0].lanes[li].angle_count = 1;
        st_ov.lane_events[0].lanes[li].angles[0] = (li == 0) ? -90 : (li == 8) ? 90 : 0;
    }
    hud_render_build_frame(&st_ov, 1000, 120, 72, 184, 17, &frame);
    assert(frame.lane_visible == 1);
    assert(frame.lane_poly_count == 0);
    assert_polys_in_bounds(frame.icon_polys, frame.icon_poly_count, 120, 72);
    int lane_dot_cnt = 0;
    for (uint8_t i = 0; i < frame.icon_poly_count; i++) {
        if (frame.icon_polys[i].kind == HUD_CMD_CIRCLE && frame.icon_polys[i].circle_type == HUD_CIRCLE_FILLED &&
            frame.icon_polys[i].cy <= 27) {
            lane_dot_cnt++;
        }
    }
    assert(lane_dot_cnt == 6); /* 3 dots left + 3 dots right */

    /* 7. Verify MOST string encoding (ASCII -> 0x01, Chinese -> 0x00 + UTF-16BE + 0x0000) */
    uint8_t enc[64];
    size_t elen = hud_encode_most_string("150", 0, enc, sizeof(enc));
    assert(elen == 5 && enc[0] == 0x01 && memcmp(enc + 1, "150\0", 4) == 0);

    elen = hud_encode_most_string("长安街", 0, enc, sizeof(enc));
    /* U+957F U+5B89 U+8857 */
    static const uint8_t expected_cn[] = { 0x00, 0x95, 0x7F, 0x5B, 0x89, 0x88, 0x57, 0x00, 0x00 };
    assert(elen == sizeof(expected_cn) && memcmp(enc, expected_cn, sizeof(expected_cn)) == 0);

    /* 8. Verify route_state=4 with maneuvers stays active, 0xFFFFFFFF dist is ignored,
     *    and lane guidance renders when lane_guidance_showing (0x0012) was omitted */
    RgdState st2;
    rgd_state_init(&st2);
    t = 0;
    t += add_u16(tlvs + t, IAP2_RGM_INDEX, 0);
    t += add_u8(tlvs + t, IAP2_RGM_MANEUVER_TYPE, 3);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_MANEUVER, tlvs, t);
    assert(rgd_state_ingest(&st2, pkt, n, 3000) == 1);

    uint8_t lane0[32]; size_t l0 = 0;
    l0 += add_u16(lane0 + l0, IAP2_LANE_POSITION, 0);
    l0 += add_u8(lane0 + l0, IAP2_LANE_STATUS, 2);
    l0 += add_u16(lane0 + l0, IAP2_LANE_ANGLE, 0);
    t = 0;
    t += add_u16(tlvs + t, IAP2_LGI_INDEX, 7);
    t += add_tlv(tlvs + t, IAP2_LGI_LANE_INFO_GROUP, lane0, l0);
    n = build_msg(pkt, IAP2_MSG_LANE_GUIDANCE_INFO, tlvs, t);
    assert(rgd_state_ingest(&st2, pkt, n, 3005) == 1);

    t = 0;
    t += add_u8(tlvs + t, IAP2_RGU_STATE, 4);
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_COUNT, 1);
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_CURRENT_LIST, 0);
    t += add_u32(tlvs + t, IAP2_RGU_DIST_TO_NEXT_MANEUVER, 0xFFFFFFFFu);
    t += add_u16(tlvs + t, IAP2_RGU_LANE_GUIDANCE_INDEX, 7);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    assert(rgd_state_ingest(&st2, pkt, n, 3010) == 1);
    assert(rgd_state_should_show(&st2, 3010) == 1);
    hud_render_build_frame(&st2, 3010, 120, 72, 184, 17, &frame);
    assert(frame.visible == 1);
    assert(frame.dist_text[0] == '\0');
    assert(frame.lane_visible == 1);

    /* 9. Verify OEM DestinationMan style (HUD_CIRCLE_FILLED + upward arrow) for type 12/24/25
     *    and route_state=2 (Arrived) fallback even when man_current is empty or stale */
    RgdState st_arr;
    rgd_state_init(&st_arr);
    st_arr.route_state = 1;
    st_arr.man_count = 1;
    st_arr.has_man_current = 1;
    st_arr.man_current_idx = 5;
    snprintf(st_arr.dest_name, sizeof(st_arr.dest_name), "Hongqiao Station");
    st_arr.maneuvers[0].valid = 1;
    st_arr.maneuvers[0].index = 5;
    st_arr.maneuvers[0].type = 12; /* ARRIVE_AT_DESTINATION */
    hud_render_build_frame(&st_arr, 4000, 120, 72, 184, 17, &frame);
    assert(frame.visible == 1);
    assert_polys_in_bounds(frame.icon_polys, frame.icon_poly_count, 120, 72);
    assert(strcmp(frame.street_text, "Hongqiao Station") == 0);
    assert(frame.icon_poly_count >= 3);
    assert(frame.icon_polys[0].kind == HUD_CMD_CIRCLE);
    assert(frame.icon_polys[0].circle_type == HUD_CIRCLE_FILLED);
    assert(frame.icon_polys[0].cx == 60);

    st_arr.maneuvers[0].type = 24; /* ARRIVE_DESTINATION_LEFT */
    hud_render_build_frame(&st_arr, 4010, 120, 72, 184, 17, &frame);
    assert_polys_in_bounds(frame.icon_polys, frame.icon_poly_count, 120, 72);
    assert(frame.icon_polys[0].kind == HUD_CMD_CIRCLE && frame.icon_polys[0].circle_type == HUD_CIRCLE_FILLED);
    assert(frame.icon_polys[0].cx == 46);

    st_arr.maneuvers[0].type = 25; /* ARRIVE_DESTINATION_RIGHT */
    hud_render_build_frame(&st_arr, 4020, 120, 72, 184, 17, &frame);
    assert_polys_in_bounds(frame.icon_polys, frame.icon_poly_count, 120, 72);
    assert(frame.icon_polys[0].kind == HUD_CMD_CIRCLE && frame.icon_polys[0].circle_type == HUD_CIRCLE_FILLED);
    assert(frame.icon_polys[0].cx == 74);

    /* Arrived route_state=2 with empty MANEUVER_CURRENT_LIST and stale turn maneuver[0] + lane */
    t = 0;
    t += add_u16(tlvs + t, IAP2_RGM_INDEX, 0);
    t += add_u8(tlvs + t, IAP2_RGM_MANEUVER_TYPE, 2); /* stale right turn */
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_MANEUVER, tlvs, t);
    assert(rgd_state_ingest(&st2, pkt, n, 4100) == 1);
    t = 0;
    t += add_u8(tlvs + t, IAP2_RGU_STATE, 2); /* Arrived */
    t += add_tlv(tlvs + t, IAP2_RGU_DESTINATION_NAME, (const uint8_t *)"Home", 4);
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_CURRENT_LIST, 0); /* will clear if 0B; test explicit 0B next */
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    assert(rgd_state_ingest(&st2, pkt, n, 4110) == 1);
    t = 0;
    t += add_u8(tlvs + t, IAP2_RGU_STATE, 2);
    t += add_tlv(tlvs + t, IAP2_RGU_MANEUVER_CURRENT_LIST, NULL, 0);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    assert(rgd_state_ingest(&st2, pkt, n, 4120) == 1);
    assert(rgd_state_should_show(&st2, 4120) == 1);
    hud_render_build_frame(&st2, 4120, 120, 72, 184, 17, &frame);
    assert(frame.visible == 1);
    assert(frame.lane_visible == 0);
    assert(strcmp(frame.street_text, "Home") == 0);
    assert_polys_in_bounds(frame.icon_polys, frame.icon_poly_count, 120, 72);
    assert(frame.icon_polys[0].kind == HUD_CMD_CIRCLE && frame.icon_polys[0].circle_type == HUD_CIRCLE_FILLED);
    assert(frame.icon_polys[0].cx == 60);

    /* 10. Verify MOST 0x021E arc angles follow verified hardware coords (0=3 o'clock, CCW) */
    RgdState st_arc;
    rgd_state_init(&st_arc);
    st_arc.route_state = 1;
    st_arc.ever_active = 1;
    st_arc.last_active_ms = 5000;
    st_arc.has_man_current = 1;
    st_arc.man_current_idx = 0;
    st_arc.man_count = 1;
    st_arc.maneuvers[0].valid = 1;
    st_arc.maneuvers[0].index = 0;
    st_arc.maneuvers[0].has_exit_angle = 1;

    /* Left -90: cx=42, cy=54, r=18, CCW from 3:00 (0) to 12:00 (900) */
    st_arc.maneuvers[0].type = 1;
    st_arc.maneuvers[0].exit_angle = -90;
    hud_render_build_frame(&st_arc, 5000, 120, 72, 184, 17, &frame);
    assert(frame.icon_polys[1].kind == HUD_CMD_CIRCLE && frame.icon_polys[1].circle_type == HUD_CIRCLE_ARC);
    assert(frame.icon_polys[1].cx == 42 && frame.icon_polys[1].cy == 54 && frame.icon_polys[1].radius == 18);
    assert(frame.icon_polys[1].start_01deg == 0u && frame.icon_polys[1].end_01deg == 900u);

    /* Right +90: cx=78, cy=54, r=18, CCW from 12:00 (900) to 9:00 (1800) */
    st_arc.maneuvers[0].type = 2;
    st_arc.maneuvers[0].exit_angle = 90;
    hud_render_build_frame(&st_arc, 5000, 120, 72, 184, 17, &frame);
    assert(frame.icon_polys[1].kind == HUD_CMD_CIRCLE && frame.icon_polys[1].circle_type == HUD_CIRCLE_ARC);
    assert(frame.icon_polys[1].cx == 78 && frame.icon_polys[1].cy == 54 && frame.icon_polys[1].radius == 18);
    assert(frame.icon_polys[1].start_01deg == 900u && frame.icon_polys[1].end_01deg == 1800u);

    /* Slight Left -45: CCW from 3:00 (0) to 1:30 (450) */
    st_arc.maneuvers[0].type = 13;
    st_arc.maneuvers[0].exit_angle = -45;
    hud_render_build_frame(&st_arc, 5000, 120, 72, 184, 17, &frame);
    assert(frame.icon_polys[1].kind == HUD_CMD_CIRCLE && frame.icon_polys[1].circle_type == HUD_CIRCLE_ARC);
    assert(frame.icon_polys[1].start_01deg == 0u && frame.icon_polys[1].end_01deg == 450u);

    /* Slight Right +45: CCW from 10:30 (1350) to 9:00 (1800) */
    st_arc.maneuvers[0].type = 14;
    st_arc.maneuvers[0].exit_angle = 45;
    hud_render_build_frame(&st_arc, 5000, 120, 72, 184, 17, &frame);
    assert(frame.icon_polys[1].kind == HUD_CMD_CIRCLE && frame.icon_polys[1].circle_type == HUD_CIRCLE_ARC);
    assert(frame.icon_polys[1].start_01deg == 1350u && frame.icon_polys[1].end_01deg == 1800u);

    /* Roundabout RHT right exit (+90 = 3 o'clock = 0): CCW from entry 6:00 (2700) to exit 3:00 (0) */
    st_arc.maneuvers[0].type = 28;
    st_arc.maneuvers[0].junction_type = 1;
    st_arc.maneuvers[0].driving_side = 0;
    st_arc.maneuvers[0].exit_angle = 90;
    hud_render_build_frame(&st_arc, 5000, 120, 72, 184, 17, &frame);
    int rb_arc_ok = 0;
    for (uint8_t i = 0; i < frame.icon_poly_count; i++) {
        if (frame.icon_polys[i].kind == HUD_CMD_CIRCLE && frame.icon_polys[i].circle_type == HUD_CIRCLE_ARC) {
            assert(frame.icon_polys[i].start_01deg == 2700u && frame.icon_polys[i].end_01deg == 0u);
            rb_arc_ok = 1;
        }
    }
    assert(rb_arc_ok);

    /* Roundabout LHT left exit (-90 = 9 o'clock = 1800): CW from 2700 -> CCW start=1800, end=2700 */
    st_arc.maneuvers[0].driving_side = 1;
    st_arc.maneuvers[0].exit_angle = -90;
    hud_render_build_frame(&st_arc, 5000, 120, 72, 184, 17, &frame);
    rb_arc_ok = 0;
    for (uint8_t i = 0; i < frame.icon_poly_count; i++) {
        if (frame.icon_polys[i].kind == HUD_CMD_CIRCLE && frame.icon_polys[i].circle_type == HUD_CIRCLE_ARC) {
            assert(frame.icon_polys[i].start_01deg == 1800u && frame.icon_polys[i].end_01deg == 2700u);
            rb_arc_ok = 1;
        }
    }
    assert(rb_arc_ok);

    /* 11. Empty CURRENT_ROAD_NAME / DESTINATION_NAME must NOT wipe cached street;
     *     newlines/non-BMP emoji are stripped and street_text caps at 24 chars */
    RgdState st_str;
    rgd_state_init(&st_str);
    t = 0;
    t += add_u8(tlvs + t, IAP2_RGU_STATE, 1);
    t += add_str(tlvs + t, IAP2_RGU_CURRENT_ROAD_NAME, "长安街");
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_COUNT, 1);
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_CURRENT_LIST, 0);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    assert(rgd_state_ingest(&st_str, pkt, n, 6000) == 1);

    /* Send empty CURRENT_ROAD_NAME delta update -> cached "长安街" must survive */
    t = 0;
    t += add_tlv(tlvs + t, IAP2_RGU_CURRENT_ROAD_NAME, (const uint8_t *)"", 1);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    assert(rgd_state_ingest(&st_str, pkt, n, 6100) == 1);
    hud_render_build_frame(&st_str, 6100, 120, 72, 184, 17, &frame);
    assert(strcmp(frame.street_text, "长安街") == 0);

    /* Multi-line + emoji maneuver desc fallback strips emoji/newlines and caps cleanly */
    t = 0;
    t += add_u16(tlvs + t, IAP2_RGM_INDEX, 40);
    t += add_u8(tlvs + t, IAP2_RGM_MANEUVER_TYPE, 2);
    t += add_str(tlvs + t, IAP2_RGM_MANEUVER_DESCRIPTION,
                 "\xF0\x9F\x93\xB7前方限速拍照\n请减速慢行进入测试高架桥主路东向西方向出口");
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_MANEUVER, tlvs, t);
    assert(rgd_state_ingest(&st_str, pkt, n, 6200) == 1);

    /* Point current maneuver to index 41 (not yet received) while 0 was never inserted -> nearest fallback finds 40 */
    t = 0;
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_COUNT, 45);
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_CURRENT_LIST, 41);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    assert(rgd_state_ingest(&st_str, pkt, n, 6250) == 1);
    hud_render_build_frame(&st_str, 6250, 120, 72, 184, 17, &frame);
    assert(frame.man_type == 2);
    assert(strcmp(frame.street_text, "长安街") == 0); /* current_road still preferred over desc */

    /* If current_road is empty, desc is sanitized (no emoji, newline -> space, <= 24 chars) */
    st_str.current_road[0] = '\0';
    hud_render_build_frame(&st_str, 6260, 120, 72, 184, 17, &frame);
    assert(strncmp(frame.street_text, "前方限速拍照 请减速慢行", strlen("前方限速拍照 请减速慢行")) == 0);
    assert(strstr(frame.street_text, "\n") == NULL);

    /* 12. Verify icon_hash stays constant when only distance changes, while content_hash changes */
    st_str.dist_maneuver_m = 400;
    st_str.has_dist_maneuver_m = 1;
    st_str.dist_maneuver_unit = 2;
    HudRenderFrame f_a, f_b;
    hud_render_build_frame(&st_str, 6300, 120, 72, 184, 17, &f_a);
    st_str.dist_maneuver_m = 350;
    hud_render_build_frame(&st_str, 6400, 120, 72, 184, 17, &f_b);
    assert(f_a.icon_hash == f_b.icon_hash);
    assert(f_a.lane_hash == f_b.lane_hash);
    assert(f_a.content_hash != f_b.content_hash);

    /* 13. Switching navigation source clears stale maneuvers/lanes/road from previous app */
    RgdState st_sw;
    rgd_state_init(&st_sw);
    t = 0;
    t += add_u16(tlvs + t, IAP2_RGM_INDEX, 8);
    t += add_u8(tlvs + t, IAP2_RGM_MANEUVER_TYPE, 2);
    t += add_str(tlvs + t, IAP2_RGM_AFTER_MANEUVER_ROAD_NAME, "Apple Road");
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_MANEUVER, tlvs, t);
    rgd_state_ingest(&st_sw, pkt, n, 7000);
    t = 0;
    t += add_u8(tlvs + t, IAP2_RGU_STATE, 1);
    t += add_str(tlvs + t, IAP2_RGU_SOURCE_NAME, "Maps");
    t += add_str(tlvs + t, IAP2_RGU_CURRENT_ROAD_NAME, "Apple Cur");
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_COUNT, 10);
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_CURRENT_LIST, 8);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    rgd_state_ingest(&st_sw, pkt, n, 7010);
    hud_render_build_frame(&st_sw, 7010, 120, 72, 184, 17, &frame);
    assert(strcmp(frame.street_text, "Apple Road") == 0);

    t = 0;
    t += add_u8(tlvs + t, IAP2_RGU_STATE, 1);
    t += add_str(tlvs + t, IAP2_RGU_SOURCE_NAME, "高德地图");
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_COUNT, 2);
    t += add_u16(tlvs + t, IAP2_RGU_MANEUVER_CURRENT_LIST, 0);
    n = build_msg(pkt, IAP2_MSG_ROUTE_GUIDANCE_UPDATE, tlvs, t);
    rgd_state_ingest(&st_sw, pkt, n, 7050);
    hud_render_build_frame(&st_sw, 7050, 120, 72, 184, 17, &frame);
    assert(frame.street_text[0] == '\0');
    assert(frame.man_type == 0);

    printf("ALL test_hud_render ASSERTIONS PASSED!\n");
    return 0;
}
