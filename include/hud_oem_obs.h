#ifndef HUD_OEM_OBS_H
#define HUD_OEM_OBS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HUD_OEM_OBS_SOCK_PATH "/tmp/hud_oem_obs.sock"

#define HUD_OEM_MAGIC_0 0x4Fu /* 'O' */
#define HUD_OEM_MAGIC_1 0x4Du /* 'M' */

#define HUD_OEM_EV_SET_VIS    1u /* 0x0204 CSetVisibility: obj_inst, val=0/1 */
#define HUD_OEM_EV_RELEASE    2u /* 0x0203 CReleaseInstance: obj_inst */
#define HUD_OEM_EV_CREATE     3u /* 0x0200 CCreateInstance: obj_inst=handle, val=type */
#define HUD_OEM_EV_SWITCH_VIS 4u /* 0x020E CSwitchVisibility: obj_inst=old, extra_inst=new */

typedef struct {
    uint8_t  magic[2];
    uint8_t  kind;
    uint8_t  val;
    uint16_t func_id;
    uint16_t obj_inst;
    uint16_t extra_inst;
    uint16_t op_type;
} HudOemEvent; /* 12 bytes */

#ifdef __cplusplus
}
#endif

#endif /* HUD_OEM_OBS_H */
