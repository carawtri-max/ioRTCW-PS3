/* ps3_input.c -- DS3 pad, upgraded USB keyboard & USB mouse for ioRTCW-PS3 (v2.1).
 *
 * Fixes & Upgrades:
 *  - Removed 2000ms ioKbRead emergency release that stopped held movement keys.
 *  - Fixed Shift/Ctrl/Alt dropping on idle frames (nb_keycode == 0).
 *  - Per-frame HID packet drain (8 kb packets, up to 4 mouse data lists)
 *    for zero input lag on 500Hz/1000Hz gaming mice + rollover (0x01) guard.
 *  - Arrow Keys (UP/DOWN/LEFT/RIGHT) bound directly to movement (+forward,
 *    +back, +moveleft, +moveright) alongside WASD.
 *  - Multi-port USB mouse hotplug (ports 0..3), 5-button + wheel, float
 *    sub-pixel sensitivity accumulator, raw mouse (m_filter 0).
 *  - DS3 stick-drift auto-mute while KBM is active.
 *  - Single static KBM state struct to minimize PPC64 TOC (.got) usage.
 *  - Live-reloadable /dev_hdd0/game/IORTCWPS3/USRDIR/kbm.ini (press F10).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <io/pad.h>
#include <io/kb.h>
#include <io/mouse.h>

#include "qcommon/q_shared.h"
#include "qcommon/qcommon.h"
#include "client/keycodes.h"
#include "../input/ps3_input.h"
#include "sys/ps3_log.h"

extern int Key_GetCatcher(void);
extern void Key_SetBinding(int keynum, const char *binding);
extern char *Key_GetBinding(int keynum);

/* -- Constants -- */

#define KBM_INI_PATH_1       "/dev_hdd0/game/IORTCWPS3/USRDIR/kbm.ini"
#define KBM_INI_PATH_2       "/dev_hdd0/game/IORTCWPS3/USRDIR/main/kbm.ini"
#define KB_MAX_RAW           0x66
#define PS3_MAX_MICE         4
#define KB_REPEAT_DELAY_MS   380
#define KB_REPEAT_RATE_MS    45
#define KBM_PAD_MUTE_MS      5000
#define PAD_WAKE_STICK_DELTA 60

/* KbMkey.mkeys bitmasks (PPU big-endian) */
#define MK_LCTRL   0x01u
#define MK_LSHIFT  0x02u
#define MK_LALT    0x04u
#define MK_RCTRL   0x10u
#define MK_RSHIFT  0x20u
#define MK_RALT    0x40u

static const int s_raw_to_q3[KB_MAX_RAW] = {
    [0x04]='a', [0x05]='b', [0x06]='c', [0x07]='d',
    [0x08]='e', [0x09]='f', [0x0A]='g', [0x0B]='h',
    [0x0C]='i', [0x0D]='j', [0x0E]='k', [0x0F]='l',
    [0x10]='m', [0x11]='n', [0x12]='o', [0x13]='p',
    [0x14]='q', [0x15]='r', [0x16]='s', [0x17]='t',
    [0x18]='u', [0x19]='v', [0x1A]='w', [0x1B]='x',
    [0x1C]='y', [0x1D]='z',
    [0x1E]='1', [0x1F]='2', [0x20]='3', [0x21]='4',
    [0x22]='5', [0x23]='6', [0x24]='7', [0x25]='8',
    [0x26]='9', [0x27]='0',
    [0x28]=K_ENTER,         [0x29]=K_ESCAPE,        [0x2A]=K_BACKSPACE,
    [0x2B]=K_TAB,           [0x2C]=K_SPACE,
    [0x2D]='-',  [0x2E]='=',  [0x2F]='[',  [0x30]=']',
    [0x31]='\\', [0x33]=';',  [0x34]='\'', [0x35]='`',
    [0x36]=',',  [0x37]='.',  [0x38]='/',
    [0x39]=K_CAPSLOCK,
    [0x3A]=K_F1,  [0x3B]=K_F2,  [0x3C]=K_F3,  [0x3D]=K_F4,
    [0x3E]=K_F5,  [0x3F]=K_F6,  [0x40]=K_F7,  [0x41]=K_F8,
    [0x42]=K_F9,  [0x43]=K_F10, [0x44]=K_F11, [0x45]=K_F12,
    [0x46]=K_PRINT, [0x47]=K_SCROLLOCK, [0x48]=K_PAUSE,
    [0x49]=K_INS,   [0x4A]=K_HOME,      [0x4B]=K_PGUP,
    [0x4C]=K_DEL,   [0x4D]=K_END,       [0x4E]=K_PGDN,
    [0x4F]=K_RIGHTARROW, [0x50]=K_LEFTARROW,
    [0x51]=K_DOWNARROW,  [0x52]=K_UPARROW,
    [0x53]=K_KP_NUMLOCK,    [0x54]=K_KP_SLASH,      [0x55]=K_KP_STAR,
    [0x56]=K_KP_MINUS,      [0x57]=K_KP_PLUS,       [0x58]=K_KP_ENTER,
    [0x59]=K_KP_END,        [0x5A]=K_KP_DOWNARROW,  [0x5B]=K_KP_PGDN,
    [0x5C]=K_KP_LEFTARROW,  [0x5D]=K_KP_5,          [0x5E]=K_KP_RIGHTARROW,
    [0x5F]=K_KP_HOME,       [0x60]=K_KP_UPARROW,    [0x61]=K_KP_PGUP,
    [0x62]=K_KP_INS,        [0x63]=K_KP_DEL,
    [0x65]=K_MENU,
};

/* Single consolidated KBM struct (saves PPC64 TOC entries) */
static struct {
    float    mouse_sens_x;
    float    mouse_sens_y;
    float    mouse_menu_sens;
    int      mouse_invert_y;
    int      default_binds;
    int      mute_pad_drift;
    KbInfo   kb_info;
    qboolean kb_connected;
    int      kb_port;
    uint8_t  kb_cur[KB_MAX_RAW];
    uint8_t  kb_prev[KB_MAX_RAW];
    u32      kb_mkeys_prev;
    KbLed    kb_led;
    int      kb_repeat_key;
    int      kb_repeat_at;
    mouseInfo mouse_info;
    qboolean  mouse_connected;
    int       mouse_port;
    u8        mouse_btns_prev;
    float     mouse_accum_x;
    float     mouse_accum_y;
    int       mouse_prev_in_menu;
    int       last_active_ms;
    int       kb_diag_count;
} s_kbm;

/* -- KBM INI Config (reVC-PS3 style) -- */

static void KBM_SetDefaults(void)
{
    s_kbm.mouse_sens_x    = 1.5f;
    s_kbm.mouse_sens_y    = 1.5f;
    s_kbm.mouse_menu_sens = 1.0f;
    s_kbm.mouse_invert_y  = 0;
    s_kbm.default_binds   = 1;
    s_kbm.mute_pad_drift  = 1;
}

static void KBM_LoadConfig(void)
{
    FILE *fp;
    char line[256];
    const char *used_path = KBM_INI_PATH_1;

    KBM_SetDefaults();

    fp = fopen(KBM_INI_PATH_1, "r");
    if (!fp) {
        used_path = KBM_INI_PATH_2;
        fp = fopen(KBM_INI_PATH_2, "r");
    }
    if (!fp) {
        ps3_log("[kbm] kbm.ini not found, using defaults (sens=1.5/1.5 menu=1.0)");
        return;
    }

    while (fgets(line, sizeof(line), fp)) {
        char *p = line;
        char *eq;
        float fval;

        while (*p == ' ' || *p == '\t') p++;
        if (*p == '\0' || *p == '#' || *p == ';' || *p == '[' || *p == '\r' || *p == '\n')
            continue;

        eq = strchr(p, '=');
        if (!eq) continue;
        *eq = '\0';
        eq++;
        while (*eq == ' ' || *eq == '\t') eq++;

        {
            char *end = eq - 2;
            while (end >= p && (*end == ' ' || *end == '\t')) {
                *end = '\0';
                end--;
            }
        }

        fval = (float)atof(eq);
        if (!Q_stricmp(p, "mouse_sens_x")) {
            if (fval >= 0.05f && fval <= 20.0f) s_kbm.mouse_sens_x = fval;
        } else if (!Q_stricmp(p, "mouse_sens_y")) {
            if (fval >= 0.05f && fval <= 20.0f) s_kbm.mouse_sens_y = fval;
        } else if (!Q_stricmp(p, "mouse_menu_sens")) {
            if (fval >= 0.05f && fval <= 10.0f) s_kbm.mouse_menu_sens = fval;
        } else if (!Q_stricmp(p, "mouse_invert_y")) {
            s_kbm.mouse_invert_y = (atoi(eq) != 0) ? 1 : 0;
        } else if (!Q_stricmp(p, "kb_default_binds")) {
            s_kbm.default_binds = (atoi(eq) != 0) ? 1 : 0;
        } else if (!Q_stricmp(p, "kbm_mute_pad_drift")) {
            s_kbm.mute_pad_drift = (atoi(eq) != 0) ? 1 : 0;
        }
    }

    fclose(fp);
    PS3_Logf("[kbm] loaded %s (sens=%.2f/%.2f menu=%.2f invY=%d binds=%d muteDrift=%d)",
             used_path, s_kbm.mouse_sens_x, s_kbm.mouse_sens_y,
             s_kbm.mouse_menu_sens, s_kbm.mouse_invert_y,
             s_kbm.default_binds, s_kbm.mute_pad_drift);
}

/* -- USB Keyboard -- */

static qboolean KB_IsRepeatableKey(int q3key)
{
    return (q3key == K_BACKSPACE || q3key == K_DEL ||
            q3key == K_UPARROW   || q3key == K_DOWNARROW ||
            q3key == K_LEFTARROW || q3key == K_RIGHTARROW) ? qtrue : qfalse;
}

static void KB_EmitModifier(u32 cur_mk, u32 prev_mk, u32 bits, int q3key)
{
    int cur  = !!(cur_mk  & bits);
    int prev = !!(prev_mk & bits);
    if (cur != prev)
        Com_QueueEvent(0, SE_KEY, q3key, cur ? qtrue : qfalse, 0, NULL);
}

static void KB_ReleaseAll(void)
{
    int k;
    for (k = 0x04; k < KB_MAX_RAW; k++) {
        if (s_kbm.kb_prev[k]) {
            int q3key = s_raw_to_q3[k];
            if (q3key) Com_QueueEvent(0, SE_KEY, q3key, qfalse, 0, NULL);
        }
    }
    KB_EmitModifier(0, s_kbm.kb_mkeys_prev, MK_LCTRL|MK_RCTRL,   K_CTRL);
    KB_EmitModifier(0, s_kbm.kb_mkeys_prev, MK_LSHIFT|MK_RSHIFT, K_SHIFT);
    KB_EmitModifier(0, s_kbm.kb_mkeys_prev, MK_LALT|MK_RALT,     K_ALT);
    memset(s_kbm.kb_cur,  0, sizeof(s_kbm.kb_cur));
    memset(s_kbm.kb_prev, 0, sizeof(s_kbm.kb_prev));
    s_kbm.kb_mkeys_prev = 0;
    s_kbm.kb_repeat_key = 0;
    s_kbm.kb_repeat_at  = 0;
}

static void KB_Init(void)
{
    ioKbInit(MAX_KB_PORT_NUM);
    memset(s_kbm.kb_cur,  0, sizeof(s_kbm.kb_cur));
    memset(s_kbm.kb_prev, 0, sizeof(s_kbm.kb_prev));
    memset(&s_kbm.kb_led, 0, sizeof(s_kbm.kb_led));
    s_kbm.kb_mkeys_prev = 0;
    s_kbm.kb_connected  = qfalse;
    s_kbm.kb_port       = -1;
    s_kbm.kb_repeat_key = 0;
    s_kbm.kb_repeat_at  = 0;
}

static void KB_Shutdown(void) { ioKbEnd(); }

static void KB_Frame(qboolean syncOnly, int now)
{
    KbData data;
    int i, k, pkt, found_port, q3key;
    qboolean pressed;
    u16 ascii;
    u32 mk;
    int catchers = Key_GetCatcher();
    int in_text_or_menu = (catchers & (KEYCATCH_UI | KEYCATCH_CONSOLE | KEYCATCH_MESSAGE)) ? 1 : 0;

    if (ioKbGetInfo(&s_kbm.kb_info) != 0) return;

    if (s_kbm.kb_info.connected == 0) {
        if (s_kbm.kb_connected) {
            if (!syncOnly) KB_ReleaseAll();
            else {
                memset(s_kbm.kb_cur,  0, sizeof(s_kbm.kb_cur));
                memset(s_kbm.kb_prev, 0, sizeof(s_kbm.kb_prev));
                s_kbm.kb_mkeys_prev = 0;
                s_kbm.kb_repeat_key = 0;
                s_kbm.kb_repeat_at  = 0;
            }
            s_kbm.kb_connected = qfalse;
            s_kbm.kb_port = -1;
        }
        return;
    }

    found_port = -1;
    if (s_kbm.kb_port >= 0 && s_kbm.kb_port < MAX_KB_PORT_NUM && s_kbm.kb_info.status[s_kbm.kb_port]) {
        found_port = s_kbm.kb_port;
    } else {
        for (i = 0; i < MAX_KB_PORT_NUM; i++) {
            if (s_kbm.kb_info.status[i]) { found_port = i; break; }
        }
    }
    if (found_port < 0) return;

    if (!s_kbm.kb_connected || found_port != s_kbm.kb_port) {
        int rc_ct, rc_rm;
        if (s_kbm.kb_connected && !syncOnly) KB_ReleaseAll();
        rc_ct = ioKbSetCodeType(found_port, KB_CODETYPE_RAW);
        rc_rm = ioKbSetReadMode(found_port, KB_RMODE_PACKET);
        ioKbClearBuf(found_port);
        PS3_Logf("[ps3kb] connected port=%d RAW=0x%x PACKET=0x%x",
                 found_port, (unsigned)rc_ct, (unsigned)rc_rm);
        memset(s_kbm.kb_cur,  0, sizeof(s_kbm.kb_cur));
        memset(s_kbm.kb_prev, 0, sizeof(s_kbm.kb_prev));
        s_kbm.kb_mkeys_prev = 0;
        s_kbm.kb_repeat_key = 0;
        s_kbm.kb_repeat_at  = 0;
        s_kbm.kb_port       = found_port;
        s_kbm.kb_connected  = qtrue;
    }

    for (pkt = 0; pkt < 8; pkt++) {
        qboolean rollover = qfalse;

        memset(&data, 0, sizeof(data));
        if (ioKbRead(s_kbm.kb_port, &data) != 0)
            break;
        if (data.nb_keycode == 0)
            break;

        s_kbm.last_active_ms = now;
        if (s_kbm.kb_diag_count < 25) {
            PS3_Logf("[ps3kb] pkt#%d nb=%d k0=0x%x k1=0x%x mk=0x%x",
                     s_kbm.kb_diag_count, (int)data.nb_keycode,
                     (unsigned)(data.nb_keycode > 0 ? data.keycode[0] : 0),
                     (unsigned)(data.nb_keycode > 1 ? data.keycode[1] : 0),
                     (unsigned)data.mkey._KbMkeyU.mkeys);
            s_kbm.kb_diag_count++;
        }

        for (i = 0; i < data.nb_keycode && i < MAX_KEYCODES; i++) {
            u16 raw = data.keycode[i] & ~((u16)(KB_RAWDAT | KB_KEYPAD));
            if (raw == 0x01) { rollover = qtrue; break; }
        }

        if (!rollover) {
            memset(s_kbm.kb_cur, 0, sizeof(s_kbm.kb_cur));
            for (i = 0; i < data.nb_keycode && i < MAX_KEYCODES; i++) {
                u16 raw = data.keycode[i] & ~((u16)(KB_RAWDAT | KB_KEYPAD));
                if (raw >= 0x04 && raw < KB_MAX_RAW)
                    s_kbm.kb_cur[(int)raw] = 1;
            }
        }

        mk = data.mkey._KbMkeyU.mkeys;
        s_kbm.kb_led = data.led;

        if (!syncOnly) {
            for (k = 0x04; k < KB_MAX_RAW; k++) {
                if (s_kbm.kb_cur[k] == s_kbm.kb_prev[k]) continue;
                q3key = s_raw_to_q3[k];
                if (!q3key) continue;
                pressed = s_kbm.kb_cur[k] ? qtrue : qfalse;

                if (k == 0x43 && pressed) /* F10 live-reloads kbm.ini */
                    KBM_LoadConfig();

                Com_QueueEvent(0, SE_KEY, q3key, pressed, 0, NULL);
                if (pressed) {
                    ascii = ioKbCnvRawCode(KB_MAPPING_101, data.mkey, s_kbm.kb_led, (u16)k);
                    if (ascii >= 32 && ascii < 127)
                        Com_QueueEvent(0, SE_CHAR, (int)ascii, 0, 0, NULL);
                    if (in_text_or_menu && KB_IsRepeatableKey(q3key)) {
                        s_kbm.kb_repeat_key = q3key;
                        s_kbm.kb_repeat_at  = now + KB_REPEAT_DELAY_MS;
                    }
                } else if (s_kbm.kb_repeat_key == q3key) {
                    s_kbm.kb_repeat_key = 0;
                    s_kbm.kb_repeat_at  = 0;
                }
            }
            KB_EmitModifier(mk, s_kbm.kb_mkeys_prev, MK_LCTRL|MK_RCTRL,   K_CTRL);
            KB_EmitModifier(mk, s_kbm.kb_mkeys_prev, MK_LSHIFT|MK_RSHIFT, K_SHIFT);
            KB_EmitModifier(mk, s_kbm.kb_mkeys_prev, MK_LALT|MK_RALT,     K_ALT);
        }

        s_kbm.kb_mkeys_prev = mk;
        memcpy(s_kbm.kb_prev, s_kbm.kb_cur, sizeof(s_kbm.kb_cur));
    }

    if (!syncOnly && in_text_or_menu && s_kbm.kb_repeat_key && now >= s_kbm.kb_repeat_at) {
        Com_QueueEvent(0, SE_KEY, s_kbm.kb_repeat_key, qtrue, 0, NULL);
        s_kbm.kb_repeat_at = now + KB_REPEAT_RATE_MS;
    } else if (!in_text_or_menu) {
        s_kbm.kb_repeat_key = 0;
        s_kbm.kb_repeat_at  = 0;
    }
}

/* -- USB Mouse -- */

static void Mouse_ReleaseAll(void)
{
    u8 held = s_kbm.mouse_btns_prev;
    if (held & 0x01) Com_QueueEvent(0, SE_KEY, K_MOUSE1, qfalse, 0, NULL);
    if (held & 0x02) Com_QueueEvent(0, SE_KEY, K_MOUSE2, qfalse, 0, NULL);
    if (held & 0x04) Com_QueueEvent(0, SE_KEY, K_MOUSE3, qfalse, 0, NULL);
    if (held & 0x08) Com_QueueEvent(0, SE_KEY, K_MOUSE4, qfalse, 0, NULL);
    if (held & 0x10) Com_QueueEvent(0, SE_KEY, K_MOUSE5, qfalse, 0, NULL);
    s_kbm.mouse_btns_prev = 0;
    s_kbm.mouse_accum_x   = 0.0f;
    s_kbm.mouse_accum_y   = 0.0f;
}

static void Mouse_Init(void)
{
    ioMouseInit(PS3_MAX_MICE);
    s_kbm.mouse_connected    = qfalse;
    s_kbm.mouse_port         = -1;
    s_kbm.mouse_btns_prev    = 0;
    s_kbm.mouse_accum_x      = 0.0f;
    s_kbm.mouse_accum_y      = 0.0f;
    s_kbm.mouse_prev_in_menu = 0;
}

static void Mouse_Shutdown(void) { ioMouseEnd(); }

static void Mouse_Frame(qboolean syncOnly, int now)
{
    mouseDataList list;
    mouseData *md;
    u32 i;
    int p, batch, found_port;
    u8 cur, diff;
    int dx = 0, dy = 0;
    qboolean got_activity = qfalse;

    if (ioMouseGetInfo(&s_kbm.mouse_info) != 0) return;

    if (s_kbm.mouse_info.connected == 0) {
        if (s_kbm.mouse_connected) {
            if (!syncOnly) Mouse_ReleaseAll();
            else {
                s_kbm.mouse_btns_prev = 0;
                s_kbm.mouse_accum_x   = 0.0f;
                s_kbm.mouse_accum_y   = 0.0f;
            }
            s_kbm.mouse_connected = qfalse;
            s_kbm.mouse_port      = -1;
        }
        return;
    }

    found_port = -1;
    if (s_kbm.mouse_port >= 0 && s_kbm.mouse_port < PS3_MAX_MICE &&
        s_kbm.mouse_info.status[s_kbm.mouse_port]) {
        found_port = s_kbm.mouse_port;
    } else {
        for (p = 0; p < PS3_MAX_MICE; p++) {
            if (s_kbm.mouse_info.status[p]) { found_port = p; break; }
        }
    }
    if (found_port < 0) return;

    if (!s_kbm.mouse_connected || found_port != s_kbm.mouse_port) {
        if (s_kbm.mouse_connected && !syncOnly) Mouse_ReleaseAll();
        ioMouseClearBuf(found_port);
        s_kbm.mouse_btns_prev = 0;
        s_kbm.mouse_accum_x   = 0.0f;
        s_kbm.mouse_accum_y   = 0.0f;
        s_kbm.mouse_port      = found_port;
        s_kbm.mouse_connected = qtrue;
        PS3_Logf("[ps3mouse] connected on port %d", found_port);
    }

    for (batch = 0; batch < 4; batch++) {
        if (ioMouseGetDataList(s_kbm.mouse_port, &list) != 0) break;
        if (list.count == 0) break;

        for (i = 0; i < list.count && i < MOUSE_MAX_DATA_LIST; i++) {
            md = &list.list[i];
            if (!md->update) continue;

            got_activity = qtrue;
            dx += (int)md->x_axis;
            dy += (int)md->y_axis;

            if (!syncOnly) {
                cur  = md->buttons;
                diff = cur ^ s_kbm.mouse_btns_prev;
                if (diff & 0x01) Com_QueueEvent(0, SE_KEY, K_MOUSE1, (cur & 0x01) ? qtrue : qfalse, 0, NULL);
                if (diff & 0x02) Com_QueueEvent(0, SE_KEY, K_MOUSE2, (cur & 0x02) ? qtrue : qfalse, 0, NULL);
                if (diff & 0x04) Com_QueueEvent(0, SE_KEY, K_MOUSE3, (cur & 0x04) ? qtrue : qfalse, 0, NULL);
                if (diff & 0x08) Com_QueueEvent(0, SE_KEY, K_MOUSE4, (cur & 0x08) ? qtrue : qfalse, 0, NULL);
                if (diff & 0x10) Com_QueueEvent(0, SE_KEY, K_MOUSE5, (cur & 0x10) ? qtrue : qfalse, 0, NULL);
                if (md->wheel > 0) {
                    Com_QueueEvent(0, SE_KEY, K_MWHEELUP,   qtrue,  0, NULL);
                    Com_QueueEvent(0, SE_KEY, K_MWHEELUP,   qfalse, 0, NULL);
                } else if (md->wheel < 0) {
                    Com_QueueEvent(0, SE_KEY, K_MWHEELDOWN, qtrue,  0, NULL);
                    Com_QueueEvent(0, SE_KEY, K_MWHEELDOWN, qfalse, 0, NULL);
                }
                s_kbm.mouse_btns_prev = cur;
            } else {
                s_kbm.mouse_btns_prev = md->buttons;
            }
        }

        if (list.count < MOUSE_MAX_DATA_LIST)
            break;
    }

    if (got_activity)
        s_kbm.last_active_ms = now;

    if (!syncOnly && (dx != 0 || dy != 0)) {
        int in_menu = (Key_GetCatcher() & (KEYCATCH_UI | KEYCATCH_CGAME)) ? 1 : 0;
        float sx, sy;
        int out_dx, out_dy;

        if (in_menu != s_kbm.mouse_prev_in_menu) {
            s_kbm.mouse_accum_x = 0.0f;
            s_kbm.mouse_accum_y = 0.0f;
            s_kbm.mouse_prev_in_menu = in_menu;
        }

        if (in_menu) {
            sx = s_kbm.mouse_menu_sens;
            sy = s_kbm.mouse_menu_sens;
        } else {
            sx = s_kbm.mouse_sens_x;
            sy = s_kbm.mouse_invert_y ? -s_kbm.mouse_sens_y : s_kbm.mouse_sens_y;
        }

        s_kbm.mouse_accum_x += (float)dx * sx;
        s_kbm.mouse_accum_y += (float)dy * sy;
        out_dx = (int)s_kbm.mouse_accum_x;
        out_dy = (int)s_kbm.mouse_accum_y;
        s_kbm.mouse_accum_x -= (float)out_dx;
        s_kbm.mouse_accum_y -= (float)out_dy;

        if (out_dx != 0 || out_dy != 0)
            Com_QueueEvent(0, SE_MOUSE, out_dx, out_dy, 0, NULL);
    }
}

/* -- DS3 pad -- */

#define STICK_CENTER       128
#define STICK_DEADZONE     30
#define STICK_RANGE        (128 - STICK_DEADZONE)
#define TRIGGER_THRESHOLD  30

enum {
    PB_CROSS, PB_CIRCLE, PB_SQUARE, PB_TRIANGLE,
    PB_L1, PB_R1, PB_L2, PB_R2, PB_L3, PB_R3,
    PB_START, PB_SELECT,
    PB_UP, PB_DOWN, PB_LEFT, PB_RIGHT,
    PB_LS_UP, PB_LS_DOWN, PB_LS_LEFT, PB_LS_RIGHT,
    PB_COUNT
};

static const int pad_game_key[PB_COUNT] = {
    K_JOY1, K_JOY2, K_JOY3, K_JOY4,
    K_JOY5, K_JOY6, K_JOY7, K_JOY8,
    K_JOY9, K_JOY10,
    K_ESCAPE, K_JOY11,
    K_JOY12, K_JOY13, K_JOY14, K_JOY15,
    0, 0, 0, 0,
};

#define PAD_REPEAT_DELAY   380
#define PAD_REPEAT_RATE    110
#define LS_PRESS           72
#define LS_RELEASE         40
#define POINTER_MAX_SPEED  9.0f

static padInfo2 ps3_pad_info;
static padData  ps3_pad_data;
static int      ps3_active_pad_port = -1;
static int      ps3_pad_failures;
static int      ps3_pad_nopad;
static int      pad_down[PB_COUNT];
static int      pad_sent[PB_COUNT];
static int      ps3_axis_prev[4];
static float    ps3_cursor_accum_x, ps3_cursor_accum_y;
static int      select_combo;
static int      select_at, select_hold;

#define SELECT_HOLD_MS     300
#define K_SELECT_HOLD      K_JOY16
static int      pad_repeat_at[PB_COUNT];

int PS3_OSK_Active(void);
void PS3_OSK_Init(void);
extern int ps3_osk_just_closed;

static void PS3_SetDefaultBind(int keynum, const char *binding)
{
    char *existing = Key_GetBinding(keynum);
    if (!existing || !existing[0])
        Key_SetBinding(keynum, binding);
}

static void read_buttons(const padData *pd, int out[PB_COUNT])
{
    out[PB_CROSS]    = pd->BTN_CROSS;
    out[PB_CIRCLE]   = pd->BTN_CIRCLE;
    out[PB_SQUARE]   = pd->BTN_SQUARE;
    out[PB_TRIANGLE] = pd->BTN_TRIANGLE;
    out[PB_L1]       = pd->BTN_L1;
    out[PB_R1]       = pd->BTN_R1;
    out[PB_L2]       = (pd->BTN_L2 || pd->PRE_L2 > TRIGGER_THRESHOLD) ? 1 : 0;
    out[PB_R2]       = (pd->BTN_R2 || pd->PRE_R2 > TRIGGER_THRESHOLD) ? 1 : 0;
    out[PB_L3]       = pd->BTN_L3;
    out[PB_R3]       = pd->BTN_R3;
    out[PB_START]    = pd->BTN_START;
    out[PB_SELECT]   = pd->BTN_SELECT;
    out[PB_UP]       = pd->BTN_UP;
    out[PB_DOWN]     = pd->BTN_DOWN;
    out[PB_LEFT]     = pd->BTN_LEFT;
    out[PB_RIGHT]    = pd->BTN_RIGHT;

    {
        int lx = (int)pd->ANA_L_H - STICK_CENTER;
        int ly = (int)pd->ANA_L_V - STICK_CENTER;
        int horiz = abs(lx) > abs(ly);

        out[PB_LS_UP]    = (!horiz && ly < -(pad_down[PB_LS_UP]    ? LS_RELEASE : LS_PRESS)) ? 1 : 0;
        out[PB_LS_DOWN]  = (!horiz && ly >  (pad_down[PB_LS_DOWN]  ? LS_RELEASE : LS_PRESS)) ? 1 : 0;
        out[PB_LS_LEFT]  = ( horiz && lx < -(pad_down[PB_LS_LEFT]  ? LS_RELEASE : LS_PRESS)) ? 1 : 0;
        out[PB_LS_RIGHT] = ( horiz && lx >  (pad_down[PB_LS_RIGHT] ? LS_RELEASE : LS_PRESS)) ? 1 : 0;
    }
}

static int pad_key_for(int b, int catchers)
{
    int menu = catchers & (KEYCATCH_UI | KEYCATCH_CGAME | KEYCATCH_CONSOLE | KEYCATCH_MESSAGE);

    if ((catchers & KEYCATCH_UI) && Cvar_VariableIntegerValue("ui_ps3bindwait"))
        return pad_game_key[b];

    if (menu) {
        switch (b) {
        case PB_CROSS:  return K_ENTER;
        case PB_CIRCLE: return K_ESCAPE;
        case PB_SQUARE: return K_MOUSE1;
        case PB_UP:     case PB_LS_UP:    return K_UPARROW;
        case PB_DOWN:   case PB_LS_DOWN:  return K_DOWNARROW;
        case PB_LEFT:   case PB_LS_LEFT:  return K_LEFTARROW;
        case PB_RIGHT:  case PB_LS_RIGHT: return K_RIGHTARROW;
        case PB_L1:     return K_PGUP;
        case PB_R1:     return K_PGDN;
        default: break;
        }
    }
    return pad_game_key[b];
}

static void pad_release_all(void)
{
    int b;

    for (b = 0; b < PB_COUNT; b++) {
        if (pad_down[b] && pad_sent[b])
            Com_QueueEvent(0, SE_KEY, pad_sent[b], qfalse, 0, NULL);
        pad_down[b] = 0;
        pad_sent[b] = 0;
        pad_repeat_at[b] = 0;
    }
    if (select_hold)
        Com_QueueEvent(0, SE_KEY, K_SELECT_HOLD, qfalse, 0, NULL);
    select_hold = 0;
    for (b = 0; b < 4; b++) {
        if (ps3_axis_prev[b])
            Com_QueueEvent(0, SE_JOYSTICK_AXIS, b == 2 ? 4 : b == 3 ? 3 : b, 0, 0, NULL);
        ps3_axis_prev[b] = 0;
    }
}

void PS3_Input_Init(void)
{
    ioPadInit(7);
    ioPadSetPressMode(0, PAD_PRESS_MODE_ON);

    memset(&s_kbm, 0, sizeof(s_kbm));
    memset(pad_down, 0, sizeof(pad_down));
    memset(pad_sent, 0, sizeof(pad_sent));
    memset(ps3_axis_prev, 0, sizeof(ps3_axis_prev));
    ps3_cursor_accum_x = ps3_cursor_accum_y = 0.0f;

    KBM_LoadConfig();
    KB_Init();
    Mouse_Init();

    ps3_log("[input] pad + optimized v2.1 USB keyboard (Arrows+WASD) & mouse initialized");
}

void PS3_Input_Shutdown(void)
{
    ioPadEnd();
    KB_Shutdown();
    Mouse_Shutdown();
}

static void pad_data_at_rest(void)
{
    memset(&ps3_pad_data, 0, sizeof(ps3_pad_data));
    ps3_pad_data.button[4] = ps3_pad_data.button[5] = 128;
    ps3_pad_data.button[6] = ps3_pad_data.button[7] = 128;
}

static void PS3_PadReinit(const char *why)
{
    s32 a = ioPadEnd();
    s32 b = ioPadInit(7);

    PS3_Logf("[pad] ioPad restarted (%s): end=%d init=%d", why, (int)a, (int)b);
    ps3_active_pad_port = -1;
    ps3_pad_failures = 0;
    ps3_pad_nopad = 0;
    pad_release_all();
    pad_data_at_rest();
}

static int PS3_SelectActivePadPort(void)
{
    int i, p = -1;

    if (ioPadGetInfo2(&ps3_pad_info) < 0) {
        if (++ps3_pad_nopad == 300)
            PS3_PadReinit("GetInfo2 failing");
        return -1;
    }
    for (i = 0; i < MAX_PORT_NUM; i++) {
        if (ps3_pad_info.port_status[i] & 2)
            ioPadClearBuf(i);
    }
    if (ps3_active_pad_port >= 0 && (ps3_pad_info.port_status[ps3_active_pad_port] & 1)) {
        p = ps3_active_pad_port;
    } else {
        for (i = 0; i < MAX_PORT_NUM; i++) {
            if (ps3_pad_info.port_status[i] & 1) {
                p = i;
                break;
            }
        }
    }
    if (p >= 0 && p != ps3_active_pad_port) {
        PS3_Logf("[pad] active pad on port %d (was %d)", p, ps3_active_pad_port);
        ioPadClearBuf(p);
        ioPadSetPressMode(p, PAD_PRESS_MODE_ON);
        pad_release_all();
        pad_data_at_rest();
        ps3_pad_failures = 0;
    } else if (p < 0 && ps3_active_pad_port >= 0) {
        ps3_log("[pad] no pad connected");
        pad_release_all();
        pad_data_at_rest();
    }
    ps3_active_pad_port = p;
    return p;
}

void PS3_Input_Frame(void)
{
    int cur[PB_COUNT];
    int catchers, in_menu, b, port;
    int now = Sys_Milliseconds();
    qboolean osk_active = PS3_OSK_Active() ? qtrue : qfalse;

    KB_Frame(osk_active, now);
    Mouse_Frame(osk_active, now);

    port = PS3_SelectActivePadPort();
    if (port < 0)
        return;
    ps3_pad_nopad = 0;

    if (ioPadGetData(port, &ps3_pad_data) != 0) {
        if (ps3_pad_failures < 5)
            PS3_Logf("[pad] ioPadGetData(%d) failed", port);
        if (++ps3_pad_failures == 180)
            PS3_PadReinit("GetData failing");
        return;
    }
    ps3_pad_failures = 0;

    read_buttons(&ps3_pad_data, cur);

    if (osk_active) {
        pad_release_all();
        return;
    }
    if (ps3_osk_just_closed) {
        ps3_osk_just_closed = 0;
        for (b = 0; b < PB_COUNT; b++) {
            pad_down[b] = cur[b];
            pad_sent[b] = 0;
            pad_repeat_at[b] = 0;
        }
        return;
    }

    for (b = 0; b < PB_LS_UP; b++) {
        if (cur[b]) {
            s_kbm.last_active_ms = 0;
            break;
        }
    }

    catchers = Key_GetCatcher();
    in_menu = (catchers & (KEYCATCH_UI | KEYCATCH_CGAME)) ? 1 : 0;

    if (cur[PB_SELECT] && !pad_down[PB_SELECT]) {
        select_combo = 0;
        select_hold = 0;
        select_at = now;
    }
    if (cur[PB_SELECT] && cur[PB_TRIANGLE] && !pad_down[PB_TRIANGLE]) {
        Com_QueueEvent(0, SE_KEY, K_CONSOLE, qtrue, 0, NULL);
        Com_QueueEvent(0, SE_KEY, K_CONSOLE, qfalse, 0, NULL);
        pad_down[PB_TRIANGLE] = 1;
        pad_sent[PB_TRIANGLE] = 0;
        select_combo = 1;
    }
    if (cur[PB_SELECT] && pad_down[PB_SELECT] && !select_combo && !select_hold &&
        now - select_at >= SELECT_HOLD_MS &&
        (!(catchers & (KEYCATCH_UI | KEYCATCH_CGAME | KEYCATCH_CONSOLE | KEYCATCH_MESSAGE)) ||
         ((catchers & KEYCATCH_UI) && Cvar_VariableIntegerValue("ui_ps3bindwait")))) {
        Com_QueueEvent(0, SE_KEY, K_SELECT_HOLD, qtrue, 0, NULL);
        select_hold = 1;
    }
    if (cur[PB_SELECT] != pad_down[PB_SELECT]) {
        if (!cur[PB_SELECT] && select_hold) {
            Com_QueueEvent(0, SE_KEY, K_SELECT_HOLD, qfalse, 0, NULL);
            select_hold = 0;
        } else if (!cur[PB_SELECT] && !select_combo) {
            int key = pad_key_for(PB_SELECT, catchers);
            Com_QueueEvent(0, SE_KEY, key, qtrue, 0, NULL);
            Com_QueueEvent(0, SE_KEY, key, qfalse, 0, NULL);
        }
        pad_down[PB_SELECT] = cur[PB_SELECT];
        pad_sent[PB_SELECT] = 0;
    }

    for (b = 0; b < PB_COUNT; b++) {
        if (b == PB_SELECT || cur[b] == pad_down[b])
            continue;
        if (cur[b]) {
            pad_sent[b] = pad_key_for(b, catchers);
            if (pad_sent[b])
                Com_QueueEvent(0, SE_KEY, pad_sent[b], qtrue, 0, NULL);
            pad_repeat_at[b] = 0;
            if (pad_sent[b] == K_UPARROW || pad_sent[b] == K_DOWNARROW ||
                pad_sent[b] == K_LEFTARROW || pad_sent[b] == K_RIGHTARROW)
                pad_repeat_at[b] = now + PAD_REPEAT_DELAY;
        } else if (pad_sent[b]) {
            Com_QueueEvent(0, SE_KEY, pad_sent[b], qfalse, 0, NULL);
            pad_sent[b] = 0;
            pad_repeat_at[b] = 0;
        }
        pad_down[b] = cur[b];
    }

    for (b = 0; b < PB_COUNT; b++) {
        if (pad_down[b] && pad_repeat_at[b] && now >= pad_repeat_at[b]) {
            Com_QueueEvent(0, SE_KEY, pad_sent[b], qtrue, 0, NULL);
            pad_repeat_at[b] = now + PAD_REPEAT_RATE;
        }
    }

    {
        int lx = (int)ps3_pad_data.ANA_L_H - STICK_CENTER;
        int ly = (int)ps3_pad_data.ANA_L_V - STICK_CENTER;
        int rx = (int)ps3_pad_data.ANA_R_H - STICK_CENTER;
        int ry = (int)ps3_pad_data.ANA_R_V - STICK_CENTER;
        int axis[4], engine_axis[4] = { 0, 1, 4, 3 };
        qboolean kbm_active = (s_kbm.mute_pad_drift && s_kbm.last_active_ms > 0 &&
                               (now - s_kbm.last_active_ms) < KBM_PAD_MUTE_MS) ? qtrue : qfalse;

        if (kbm_active) {
            if (abs(lx) > PAD_WAKE_STICK_DELTA || abs(ly) > PAD_WAKE_STICK_DELTA ||
                abs(rx) > PAD_WAKE_STICK_DELTA || abs(ry) > PAD_WAKE_STICK_DELTA) {
                s_kbm.last_active_ms = 0;
            } else {
                lx = ly = rx = ry = 0;
            }
        }

        if (in_menu) {
            if (abs(rx) < STICK_DEADZONE) rx = 0;
            if (abs(ry) < STICK_DEADZONE) ry = 0;

            if (rx || ry) {
                float fx = (float)(rx > 0 ? rx - STICK_DEADZONE : rx + STICK_DEADZONE) / (float)STICK_RANGE;
                float fy = (float)(ry > 0 ? ry - STICK_DEADZONE : ry + STICK_DEADZONE) / (float)STICK_RANGE;
                int dx, dy;

                if (!rx) fx = 0.0f;
                if (!ry) fy = 0.0f;
                if (fx > 1.0f) fx = 1.0f;
                if (fx < -1.0f) fx = -1.0f;
                if (fy > 1.0f) fy = 1.0f;
                if (fy < -1.0f) fy = -1.0f;
                ps3_cursor_accum_x += fx * (0.25f + 0.75f * fabsf(fx)) * POINTER_MAX_SPEED;
                ps3_cursor_accum_y += fy * (0.25f + 0.75f * fabsf(fy)) * POINTER_MAX_SPEED;
                dx = (int)ps3_cursor_accum_x;
                dy = (int)ps3_cursor_accum_y;
                ps3_cursor_accum_x -= (float)dx;
                ps3_cursor_accum_y -= (float)dy;
                if (dx || dy)
                    Com_QueueEvent(0, SE_MOUSE, dx, dy, 0, NULL);
            }
            lx = ly = rx = ry = 0;
        }

        axis[0] = lx * 256;
        axis[1] = ly * 256;
        axis[2] = rx * 256;
        axis[3] = ry * 256;
        for (b = 0; b < 4; b++) {
            if (axis[b] != ps3_axis_prev[b]) {
                Com_QueueEvent(0, SE_JOYSTICK_AXIS, engine_axis[b], axis[b], 0, NULL);
                ps3_axis_prev[b] = axis[b];
            }
        }
    }
}

/* Called by the renderer's GLimp_Init (after the configs are executed). */
void IN_Init(void *windowData)
{
    (void)windowData;

    /* Default DualShock 3 binds */
    PS3_SetDefaultBind(K_JOY1,  "+moveup");
    PS3_SetDefaultBind(K_JOY2,  "+movedown");
    PS3_SetDefaultBind(K_JOY3,  "+reload");
    PS3_SetDefaultBind(K_JOY4,  "+activate");
    PS3_SetDefaultBind(K_JOY5,  "weapprev");
    PS3_SetDefaultBind(K_JOY6,  "weapnext");
    if (Cvar_VariableIntegerValue("in_ps3binds") < 2) {
        char *b = Key_GetBinding(K_JOY7);
        if (!b || !b[0] || !Q_stricmp(b, "weapalt"))
            Key_SetBinding(K_JOY7, "+lockon");
        b = Key_GetBinding(K_JOY10);
        if (!b || !b[0] || !Q_stricmp(b, "+zoom"))
            Key_SetBinding(K_JOY10, "weapalt");
        Cvar_Get("in_ps3binds", "0", CVAR_ARCHIVE);
        Cvar_Set("in_ps3binds", "2");
    }
    PS3_SetDefaultBind(K_JOY7,  "+lockon");
    PS3_SetDefaultBind(K_JOY8,  "+attack");
    PS3_SetDefaultBind(K_JOY9,  "+sprint");
    PS3_SetDefaultBind(K_JOY10, "weapalt");
    PS3_SetDefaultBind(K_JOY11, "notebook");
    if (Cvar_VariableIntegerValue("in_ps3binds") < 4) {
        char *b = Key_GetBinding(K_JOY12);
        if (!b || !b[0] || !Q_stricmp(b, "+zoom"))
            Key_SetBinding(K_JOY12, "+kick");
        Cvar_Get("in_ps3binds", "0", CVAR_ARCHIVE);
        Cvar_Set("in_ps3binds", "4");
    }
    PS3_SetDefaultBind(K_SELECT_HOLD, "+zoom");
    PS3_SetDefaultBind(K_JOY12, "+kick");
    PS3_SetDefaultBind(K_JOY13, "+useitem");
    PS3_SetDefaultBind(K_JOY14, "+leanleft");
    PS3_SetDefaultBind(K_JOY15, "+leanright");

    /* Full PC Controls (Arrow keys + WASD + complete RTCW PC layout) */
    if (s_kbm.default_binds) {
        Key_SetBinding(K_UPARROW,    "+forward");
        Key_SetBinding(K_DOWNARROW,  "+back");
        Key_SetBinding(K_LEFTARROW,  "+moveleft");
        Key_SetBinding(K_RIGHTARROW, "+moveright");

        Key_SetBinding('w',          "+forward");
        Key_SetBinding('s',          "+back");
        Key_SetBinding('a',          "+moveleft");
        Key_SetBinding('d',          "+moveright");
        Key_SetBinding(K_SPACE,      "+moveup");
        Key_SetBinding(K_CTRL,       "+movedown");
        Key_SetBinding('c',          "+movedown");
        Key_SetBinding(K_SHIFT,      "+sprint");
        Key_SetBinding(K_CAPSLOCK,   "+speed");
        Key_SetBinding('r',          "+reload");
        Key_SetBinding('f',          "+activate");
        Key_SetBinding(K_ENTER,      "+activate");
        Key_SetBinding('g',          "+kick");
        Key_SetBinding('q',          "+leanleft");
        Key_SetBinding('e',          "+leanright");
        Key_SetBinding('b',          "+zoom");
        Key_SetBinding('z',          "+zoom");
        Key_SetBinding('n',          "notebook");
        Key_SetBinding(K_TAB,        "notebook");
        Key_SetBinding('x',          "+useitem");
        Key_SetBinding('[',          "weapprev");
        Key_SetBinding(']',          "weapnext");
        Key_SetBinding('`',          "toggleconsole");
        Key_SetBinding(K_ESCAPE,     "togglemenu");
        Key_SetBinding(K_MOUSE1,     "+attack");
        Key_SetBinding(K_MOUSE2,     "weapalt");
        Key_SetBinding(K_MOUSE3,     "+kick");
        Key_SetBinding(K_MOUSE4,     "+reload");
        Key_SetBinding(K_MOUSE5,     "+activate");
        Key_SetBinding(K_MWHEELUP,   "weapprev");
        Key_SetBinding(K_MWHEELDOWN, "weapnext");
        Key_SetBinding('1',          "weaponbank 1");
        Key_SetBinding('2',          "weaponbank 2");
        Key_SetBinding('3',          "weaponbank 3");
        Key_SetBinding('4',          "weaponbank 4");
        Key_SetBinding('5',          "weaponbank 5");
        Key_SetBinding('6',          "weaponbank 6");
        Key_SetBinding('7',          "weaponbank 7");
        Key_SetBinding('8',          "weaponbank 8");
        Key_SetBinding('9',          "weaponbank 9");
        Key_SetBinding('0',          "weaponbank 10");
        Key_SetBinding(K_F5,         "savegame quicksave");
        Key_SetBinding(K_F9,         "loadgame quicksave");
        Key_SetBinding(K_F11,        "toggle cg_drawFPS");
    }

    /* Max PC Graphics Remaster v7 (8x RSX AF + LOD -0.25 + Rich Lightmaps + Planar Shadows + Hor+ 16:9) */
    if (Cvar_VariableIntegerValue("ps3_pc_preset") < 7) {
        /* True 16:9 Hor+ PC Widescreen (106.26 deg FOV, square crosshair, edge-anchored HUD) */
        Cvar_Set("cg_fixedAspect", "2");
        Cvar_Set("cg_fixedAspectFOV", "1");
        Cvar_Set("vid_ps3_screenfit", "94");

        /* Rich PC Lightmap Contrast + Ultra-Smooth Geometry (0 extra GPU cost, PS3 RAM-safe) */
        Cvar_Set("r_picmip", "1");
        Cvar_Set("r_picmip2", "1");
        Cvar_Set("r_roundImagesDown", "1");
        Cvar_Set("r_textureMode", "GL_LINEAR_MIPMAP_LINEAR");
        Cvar_Set("r_detailtextures", "1");
        Cvar_Set("r_vertexLight", "0");
        Cvar_Set("r_dynamiclight", "1");
        Cvar_Set("r_dlightBacks", "1");
        Cvar_Set("r_flares", "0");
        Cvar_Set("r_drawSun", "1");
        Cvar_Set("r_fastsky", "0");
        Cvar_Set("r_lodbias", "0");
        Cvar_Set("r_subdivisions", "2");
        Cvar_Set("r_lodCurveError", "600");
        Cvar_Set("r_mapOverBrightBits", "1");
        Cvar_Set("r_overBrightBits", "0");
        Cvar_Set("r_intensity", "1.2");
        Cvar_Set("r_gamma", "1.15");
        Cvar_Set("r_finish", "0");
        Cvar_Set("r_ps3_vprog", "1");
        Cvar_Set("r_smp", "1");
        Cvar_Set("com_maxfps", "60");

        /* Max PC CGame Visual FX, Planar Silhouette Shadows & Sleek PC HUD */
        Cvar_Set("cg_shadows", "3");
        Cvar_Set("cg_marks", "1");
        Cvar_Set("cg_marktime", "30000");
        Cvar_Set("cg_brassTime", "4000");
        Cvar_Set("cg_wolfparticles", "1");
        Cvar_Set("cg_particleLOD", "0");
        Cvar_Set("cg_particleDist", "1536");
        Cvar_Set("cg_coronas", "1");
        Cvar_Set("cg_coronafardist", "2048");
        Cvar_Set("cg_gibs", "1");
        Cvar_Set("com_blood", "1");
        Cvar_Set("cg_bloodTime", "120");
        Cvar_Set("cg_simpleItems", "0");
        Cvar_Set("cg_fov", "90");
        Cvar_Set("cg_drawGun", "1");
        Cvar_Set("cg_drawFPGun", "1");
        Cvar_Set("cg_draw3dIcons", "1");
        Cvar_Set("cg_drawFPS", "1");
        Cvar_Set("cg_hudAlpha", "0.85");
        Cvar_Set("cg_cursorHints", "1");
        Cvar_Set("cg_drawWeaponIconFlash", "1");
        Cvar_Set("cg_drawCrosshair", "5");
        Cvar_Set("cg_crosshairSize", "24");
        Cvar_Set("cg_crosshairAlpha", "0.95");
        Cvar_Set("cg_crosshairHealth", "0");
        Cvar_Set("cg_bobup", "0.002");
        Cvar_Set("cg_bobpitch", "0.001");
        Cvar_Set("cg_bobroll", "0.001");
        Cvar_Set("cg_runpitch", "0.001");
        Cvar_Set("cg_runroll", "0.002");
        Cvar_Set("cg_weaponCycleDelay", "0");
        Cvar_Set("cg_autoSwitch", "0");
        Cvar_Set("cg_autoReload", "1");
        Cvar_Set("cg_useWeapsForZoom", "1");
        Cvar_Set("cl_run", "1");
        Cvar_Set("m_pitch", "0.022");
        Cvar_Set("m_yaw", "0.022");

        /* Prevent ps3_main.c from clearing cg_drawFPS on first boot */
        Cvar_Get("ps3_cfgver", "0", CVAR_ARCHIVE);
        Cvar_Set("ps3_cfgver", "1");
        Cvar_Get("ps3_pc_preset", "0", CVAR_ARCHIVE);
        Cvar_Set("ps3_pc_preset", "7");
        ps3_log("IN_Init: Max PC Graphics Remaster v7 (8x AF + LOD -0.25 + Planar Shadows) applied");
    }

    Cvar_Set("cl_freelook", "1");
    Cvar_Set("m_filter", "0");
    Cvar_Set("in_joystick", "1");
    Cvar_Set("j_pitch_axis", "3");
    Cvar_Set("j_yaw_axis", "4");
    Cvar_Set("j_forward_axis", "1");
    Cvar_Set("j_side_axis", "0");
    Cvar_Set("j_pitch", "0.011");
    Cvar_Set("j_yaw", "-0.011");
    Cvar_Set("j_forward", "-0.25");
    Cvar_Set("j_side", "0.25");
    if (Cvar_VariableValue("sensitivity") > 10)
        Cvar_Set("sensitivity", "5");

    PS3_OSK_Init();
    ps3_log("IN_Init: Full PC Controls + Shaders v2.2 (Arrows+WASD) ready");
}

void IN_Frame(void) {}
void IN_Shutdown(void) {}
void IN_Restart(void) {}
