/* ps3_input.c -- DS3 pad, USB keyboard and USB mouse for iortcw SP.
 *
 * Upgraded USB KBM layer (reVC-PS3 style):
 *  - Fixed PSL1GHT ioKbRead KB_RMODE_PACKET hold-key bug (removed 2000ms
 *    emergency timeout that dropped held WASD keys every 2 seconds).
 *  - Fixed modifier keys (Shift sprint / Ctrl crouch / Alt) dropping on
 *    idle frames when ioKbRead returns nb_keycode == 0.
 *  - Drains up to 8 queued USB HID packets per frame so rapid key taps
 *    are never missed; guards against HID rollover (0x01) ghost wipes.
 *  - Multi-port USB mouse hotplug scan (ports 0..3 instead of hardcoded 0).
 *  - 5-button mouse (MOUSE1..MOUSE5) + scroll wheel + float sub-pixel
 *    sensitivity accumulator.
 *  - Live-reloadable /dev_hdd0/game/IORTCWPS3/USRDIR/kbm.ini (press F10
 *    in-game to reload sensitivity/invert settings without restarting).
 *  - Complete default PC FPS keybinds (WASD, Shift, Ctrl, Space, R, F,
 *    Q/E lean, 1-0 weapons, Mouse1/2/3, Wheel, F5/F9 quicksave/load)
 *    while preserving 100% of DualShock 3 functionality.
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

/* -- KBM INI Config (reVC-PS3 style) -- */

#define KBM_INI_PATH_1  "/dev_hdd0/game/IORTCWPS3/USRDIR/kbm.ini"
#define KBM_INI_PATH_2  "/dev_hdd0/game/IORTCWPS3/USRDIR/main/kbm.ini"

static float s_kbm_mouse_sens_x    = 1.5f;
static float s_kbm_mouse_sens_y    = 1.5f;
static float s_kbm_mouse_menu_sens = 1.0f;
static int   s_kbm_mouse_invert_y  = 0;
static int   s_kbm_default_binds   = 1;

static void KBM_LoadConfig(void)
{
    FILE *fp;
    char line[256];
    const char *used_path = KBM_INI_PATH_1;

    fp = fopen(KBM_INI_PATH_1, "r");
    if (!fp) {
        used_path = KBM_INI_PATH_2;
        fp = fopen(KBM_INI_PATH_2, "r");
    }
    if (!fp) {
        ps3_log("[kbm] kbm.ini not found, using defaults (sens=1.5/1.5, menu=1.0, invert_y=0)");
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

        /* Trim trailing whitespace from key */
        {
            char *end = eq - 2;
            while (end >= p && (*end == ' ' || *end == '\t')) {
                *end = '\0';
                end--;
            }
        }

        fval = (float)atof(eq);
        if (!Q_stricmp(p, "mouse_sens_x")) {
            if (fval > 0.05f && fval <= 20.0f) s_kbm_mouse_sens_x = fval;
        } else if (!Q_stricmp(p, "mouse_sens_y")) {
            if (fval > 0.05f && fval <= 20.0f) s_kbm_mouse_sens_y = fval;
        } else if (!Q_stricmp(p, "mouse_menu_sens")) {
            if (fval > 0.05f && fval <= 10.0f) s_kbm_mouse_menu_sens = fval;
        } else if (!Q_stricmp(p, "mouse_invert_y")) {
            s_kbm_mouse_invert_y = (atoi(eq) != 0) ? 1 : 0;
        } else if (!Q_stricmp(p, "kb_default_binds")) {
            s_kbm_default_binds = (atoi(eq) != 0) ? 1 : 0;
        }
    }

    fclose(fp);
    PS3_Logf("[kbm] loaded %s (sens=%.2f/%.2f menu=%.2f invert_y=%d default_binds=%d)",
             used_path, s_kbm_mouse_sens_x, s_kbm_mouse_sens_y,
             s_kbm_mouse_menu_sens, s_kbm_mouse_invert_y, s_kbm_default_binds);
}

/* -- USB Keyboard -- */

/* Raw USB HID usage code (0x04-0x65) -> Q3 keynum (0 = unmapped).
 * Letters are always lowercase; shifted chars come via SE_CHAR. */
static const int s_raw_to_q3[256] = {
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
    [0x28]=K_ENTER,     [0x29]=K_ESCAPE,    [0x2A]=K_BACKSPACE,
    [0x2B]=K_TAB,       [0x2C]=K_SPACE,
    [0x2D]='-',  [0x2E]='=',  [0x2F]='[',  [0x30]=']',
    [0x31]='\\', [0x33]=';',  [0x34]='\'', [0x35]='`',
    [0x36]=',',  [0x37]='.',  [0x38]='/',
    [0x39]=K_CAPSLOCK,
    [0x3A]=K_F1,  [0x3B]=K_F2,  [0x3C]=K_F3,  [0x3D]=K_F4,
    [0x3E]=K_F5,  [0x3F]=K_F6,  [0x40]=K_F7,  [0x41]=K_F8,
    [0x42]=K_F9,  [0x43]=K_F10, [0x44]=K_F11, [0x45]=K_F12,
    [0x46]=K_PRINT, [0x47]=K_SCROLLOCK, [0x48]=K_PAUSE,
    [0x49]=K_INS,  [0x4A]=K_HOME, [0x4B]=K_PGUP,
    [0x4C]=K_DEL,  [0x4D]=K_END,  [0x4E]=K_PGDN,
    [0x4F]=K_RIGHTARROW, [0x50]=K_LEFTARROW,
    [0x51]=K_DOWNARROW,  [0x52]=K_UPARROW,
    [0x53]=K_KP_NUMLOCK,    [0x54]=K_KP_SLASH,  [0x55]=K_KP_STAR,
    [0x56]=K_KP_MINUS,      [0x57]=K_KP_PLUS,   [0x58]=K_KP_ENTER,
    [0x59]=K_KP_END,        [0x5A]=K_KP_DOWNARROW, [0x5B]=K_KP_PGDN,
    [0x5C]=K_KP_LEFTARROW,  [0x5D]=K_KP_5,      [0x5E]=K_KP_RIGHTARROW,
    [0x5F]=K_KP_HOME,       [0x60]=K_KP_UPARROW,[0x61]=K_KP_PGUP,
    [0x62]=K_KP_INS,        [0x63]=K_KP_DEL,
    [0x65]=K_MENU,
};

/* KbMkey.mkeys bitmasks (PPU big-endian; l_ctrl is bit 0 per header comment) */
#define MK_LCTRL   0x01u
#define MK_LSHIFT  0x02u
#define MK_LALT    0x04u
#define MK_RCTRL   0x10u
#define MK_RSHIFT  0x20u
#define MK_RALT    0x40u

static KbInfo   s_kb_info;
static qboolean s_kb_connected = qfalse;
static int      s_kb_port = -1;
static uint8_t  s_kb_cur[256];
static uint8_t  s_kb_prev[256];
static u32      s_kb_mkeys_prev = 0;
static KbLed    s_kb_led;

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
    for (k = 1; k < 256; k++) {
        if (s_kb_prev[k]) {
            int q3key = s_raw_to_q3[k];
            if (q3key) Com_QueueEvent(0, SE_KEY, q3key, qfalse, 0, NULL);
        }
    }
    KB_EmitModifier(0, s_kb_mkeys_prev, MK_LCTRL|MK_RCTRL,   K_CTRL);
    KB_EmitModifier(0, s_kb_mkeys_prev, MK_LSHIFT|MK_RSHIFT, K_SHIFT);
    KB_EmitModifier(0, s_kb_mkeys_prev, MK_LALT|MK_RALT,     K_ALT);
    memset(s_kb_cur,  0, sizeof(s_kb_cur));
    memset(s_kb_prev, 0, sizeof(s_kb_prev));
    s_kb_mkeys_prev = 0;
}

static void KB_Init(void)
{
    ioKbInit(MAX_KB_PORT_NUM);
    memset(s_kb_cur,  0, sizeof(s_kb_cur));
    memset(s_kb_prev, 0, sizeof(s_kb_prev));
    memset(&s_kb_led, 0, sizeof(s_kb_led));
    s_kb_mkeys_prev = 0;
    s_kb_connected = qfalse;
    s_kb_port = -1;
}

static void KB_Shutdown(void) { ioKbEnd(); }

/* If syncOnly, update state without emitting events (for OSK). */
static void KB_Frame(qboolean syncOnly)
{
    KbData data;
    int i, k, pkt, found_port, q3key;
    qboolean pressed;
    u16 ascii;
    u32 mk;

    if (ioKbGetInfo(&s_kb_info) != 0) return;

    if (s_kb_info.connected == 0) {
        if (s_kb_connected) {
            if (!syncOnly) KB_ReleaseAll();
            else {
                memset(s_kb_cur,  0, sizeof(s_kb_cur));
                memset(s_kb_prev, 0, sizeof(s_kb_prev));
                s_kb_mkeys_prev = 0;
            }
            s_kb_connected = qfalse;
            s_kb_port = -1;
        }
        return;
    }

    found_port = -1;
    for (i = 0; i < MAX_KB_PORT_NUM; i++) {
        if (s_kb_info.status[i]) { found_port = i; break; }
    }
    if (found_port < 0) return;

    if (!s_kb_connected || found_port != s_kb_port) {
        int rc_ct, rc_rm;
        if (s_kb_connected && !syncOnly) KB_ReleaseAll();
        rc_ct = ioKbSetCodeType(found_port, KB_CODETYPE_RAW);
        rc_rm = ioKbSetReadMode(found_port, KB_RMODE_PACKET);
        ioKbClearBuf(found_port);
        PS3_Logf("[ps3kb] connected port=%d CodeType(RAW)=0x%x ReadMode(PACKET)=0x%x",
                 found_port, (unsigned)rc_ct, (unsigned)rc_rm);
        memset(s_kb_cur,  0, sizeof(s_kb_cur));
        memset(s_kb_prev, 0, sizeof(s_kb_prev));
        s_kb_mkeys_prev = 0;
        s_kb_port = found_port;
        s_kb_connected = qtrue;
    }

    /* Drain up to 8 queued HID state packets per frame.
     * IMPORTANT: In KB_RMODE_PACKET, ioKbRead returns nb_keycode == 0 when
     * no state change occurred (e.g., while holding W/A/S/D or Shift).
     * When all keys are released, PS3 sends a packet with nb_keycode == 1
     * and raw == 0x00. Therefore, on nb_keycode == 0 we MUST stop and keep
     * all currently held keys and modifiers intact! */
    for (pkt = 0; pkt < 8; pkt++) {
        qboolean rollover = qfalse;

        memset(&data, 0, sizeof(data));
        if (ioKbRead(s_kb_port, &data) != 0)
            break;
        if (data.nb_keycode == 0)
            break;

        /* Check for USB HID rollover error (0x01) so cheap membrane
         * keyboards don't wipe held WASD keys when 3+ keys are pressed. */
        for (i = 0; i < data.nb_keycode && i < MAX_KEYCODES; i++) {
            u16 raw = data.keycode[i] & ~((u16)(KB_RAWDAT | KB_KEYPAD));
            if (raw == 0x01) {
                rollover = qtrue;
                break;
            }
        }

        if (!rollover) {
            memset(s_kb_cur, 0, sizeof(s_kb_cur));
            for (i = 0; i < data.nb_keycode && i < MAX_KEYCODES; i++) {
                u16 raw = data.keycode[i] & ~((u16)(KB_RAWDAT | KB_KEYPAD));
                if (raw >= 0x04 && raw < 256)
                    s_kb_cur[(int)raw] = 1;
            }
        }

        mk = data.mkey._KbMkeyU.mkeys;
        s_kb_led = data.led;

        if (!syncOnly) {
            for (k = 1; k < 256; k++) {
                if (s_kb_cur[k] == s_kb_prev[k]) continue;
                q3key = s_raw_to_q3[k];
                if (!q3key) continue;
                pressed = s_kb_cur[k] ? qtrue : qfalse;

                /* F10 live-reloads kbm.ini */
                if (k == 0x43 && pressed)
                    KBM_LoadConfig();

                Com_QueueEvent(0, SE_KEY, q3key, pressed, 0, NULL);
                if (pressed) {
                    ascii = ioKbCnvRawCode(KB_MAPPING_101, data.mkey, s_kb_led, (u16)k);
                    if (ascii >= 32 && ascii < 127)
                        Com_QueueEvent(0, SE_CHAR, (int)ascii, 0, 0, NULL);
                }
            }
            KB_EmitModifier(mk, s_kb_mkeys_prev, MK_LCTRL|MK_RCTRL,   K_CTRL);
            KB_EmitModifier(mk, s_kb_mkeys_prev, MK_LSHIFT|MK_RSHIFT, K_SHIFT);
            KB_EmitModifier(mk, s_kb_mkeys_prev, MK_LALT|MK_RALT,     K_ALT);
        }

        s_kb_mkeys_prev = mk;
        memcpy(s_kb_prev, s_kb_cur, sizeof(s_kb_cur));
    }
}

/* -- USB Mouse -- */

#define PS3_MAX_MICE 4

static mouseInfo s_mouse_info;
static qboolean  s_mouse_connected = qfalse;
static int       s_mouse_port = -1;
static u8        s_mouse_btns_prev = 0;
static float     s_mouse_accum_x = 0.0f;
static float     s_mouse_accum_y = 0.0f;

static void Mouse_ReleaseAll(void)
{
    u8 held = s_mouse_btns_prev;
    if (held & 0x01) Com_QueueEvent(0, SE_KEY, K_MOUSE1, qfalse, 0, NULL);
    if (held & 0x02) Com_QueueEvent(0, SE_KEY, K_MOUSE2, qfalse, 0, NULL);
    if (held & 0x04) Com_QueueEvent(0, SE_KEY, K_MOUSE3, qfalse, 0, NULL);
    if (held & 0x08) Com_QueueEvent(0, SE_KEY, K_MOUSE4, qfalse, 0, NULL);
    if (held & 0x10) Com_QueueEvent(0, SE_KEY, K_MOUSE5, qfalse, 0, NULL);
    s_mouse_btns_prev = 0;
    s_mouse_accum_x = 0.0f;
    s_mouse_accum_y = 0.0f;
}

static void Mouse_Init(void)
{
    ioMouseInit(PS3_MAX_MICE);
    s_mouse_connected = qfalse;
    s_mouse_port = -1;
    s_mouse_btns_prev = 0;
    s_mouse_accum_x = 0.0f;
    s_mouse_accum_y = 0.0f;
}

static void Mouse_Shutdown(void) { ioMouseEnd(); }

static void Mouse_Frame(qboolean syncOnly)
{
    mouseDataList list;
    mouseData *md;
    u32 i;
    int p, found_port;
    u8 cur, diff;
    int dx = 0, dy = 0;

    if (ioMouseGetInfo(&s_mouse_info) != 0) return;

    if (s_mouse_info.connected == 0) {
        if (s_mouse_connected) {
            if (!syncOnly) Mouse_ReleaseAll();
            else {
                s_mouse_btns_prev = 0;
                s_mouse_accum_x = 0.0f;
                s_mouse_accum_y = 0.0f;
            }
            s_mouse_connected = qfalse;
            s_mouse_port = -1;
        }
        return;
    }

    /* Scan all USB mouse ports (fixes wireless dongles & USB hubs landing on port 1+) */
    found_port = -1;
    if (s_mouse_port >= 0 && s_mouse_port < PS3_MAX_MICE && s_mouse_info.status[s_mouse_port]) {
        found_port = s_mouse_port;
    } else {
        for (p = 0; p < PS3_MAX_MICE; p++) {
            if (s_mouse_info.status[p]) {
                found_port = p;
                break;
            }
        }
    }
    if (found_port < 0) return;

    if (!s_mouse_connected || found_port != s_mouse_port) {
        if (s_mouse_connected && !syncOnly) Mouse_ReleaseAll();
        ioMouseClearBuf(found_port);
        s_mouse_btns_prev = 0;
        s_mouse_accum_x = 0.0f;
        s_mouse_accum_y = 0.0f;
        s_mouse_port = found_port;
        s_mouse_connected = qtrue;
        PS3_Logf("[ps3mouse] connected on port %d", found_port);
    }

    if (ioMouseGetDataList(s_mouse_port, &list) != 0) return;
    if (list.count == 0) return;

    for (i = 0; i < list.count && i < MOUSE_MAX_DATA_LIST; i++) {
        md = &list.list[i];
        if (!md->update) continue;

        dx += (int)md->x_axis;
        dy += (int)md->y_axis;

        if (!syncOnly) {
            cur  = md->buttons;
            diff = cur ^ s_mouse_btns_prev;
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
            s_mouse_btns_prev = cur;
        } else {
            s_mouse_btns_prev = md->buttons;
        }
    }

    if (!syncOnly && (dx != 0 || dy != 0)) {
        int in_menu = (Key_GetCatcher() & (KEYCATCH_UI | KEYCATCH_CGAME)) ? 1 : 0;
        float sx, sy;
        int out_dx, out_dy;

        if (in_menu) {
            sx = s_kbm_mouse_menu_sens;
            sy = s_kbm_mouse_menu_sens;
        } else {
            sx = s_kbm_mouse_sens_x;
            sy = s_kbm_mouse_invert_y ? -s_kbm_mouse_sens_y : s_kbm_mouse_sens_y;
        }

        s_mouse_accum_x += (float)dx * sx;
        s_mouse_accum_y += (float)dy * sy;
        out_dx = (int)s_mouse_accum_x;
        out_dy = (int)s_mouse_accum_y;
        s_mouse_accum_x -= (float)out_dx;
        s_mouse_accum_y -= (float)out_dy;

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
    /* left stick as a d-pad: only produces keys in menus */
    PB_LS_UP, PB_LS_DOWN, PB_LS_LEFT, PB_LS_RIGHT,
    PB_COUNT
};

/* In game every button is a bindable key. */
static const int pad_game_key[PB_COUNT] = {
    K_JOY1, K_JOY2, K_JOY3, K_JOY4,      /* cross circle square triangle */
    K_JOY5, K_JOY6, K_JOY7, K_JOY8,      /* L1 R1 L2 R2 */
    K_JOY9, K_JOY10,                     /* L3 R3 */
    K_ESCAPE, K_JOY11,                   /* start select */
    K_JOY12, K_JOY13, K_JOY14, K_JOY15,  /* d-pad */
    0, 0, 0, 0,                          /* left stick directions: nothing in game */
};

/* Menu navigation auto-repeat for held arrows (d-pad / left stick). */
#define PAD_REPEAT_DELAY   380
#define PAD_REPEAT_RATE    110
/* Left stick as d-pad, with hysteresis so it does not chatter. */
#define LS_PRESS           72
#define LS_RELEASE         40
/* Right stick pointer (menu units per frame at full tilt). */
#define POINTER_MAX_SPEED  9.0f

static padInfo2 ps3_pad_info;
static padData  ps3_pad_data;
static int      ps3_active_pad_port = -1;  /* -1: no pad */
static int      ps3_pad_failures;           /* ioPadGetData errors in a row */
static int      ps3_pad_nopad;              /* frames without a usable pad */
static int      pad_down[PB_COUNT];      /* state as last reported to the engine */
static int      pad_sent[PB_COUNT];      /* key sent for the press, released with it */
static int      ps3_axis_prev[4];
static float    ps3_cursor_accum_x, ps3_cursor_accum_y;
static int      select_combo;
static int      select_at, select_hold;     /* SELECT held: its own key */

/* SELECT tapped = K_JOY11 (notebook), held longer = K_JOY16 (binoculars)
 * until released; the menus name it "SELECT (HOLD)" (cl_ui.c) */
#define SELECT_HOLD_MS     300
#define K_SELECT_HOLD      K_JOY16
static int      pad_repeat_at[PB_COUNT]; /* next auto-repeat time, 0 = none */

int PS3_OSK_Active(void);          /* ps3_osk.c */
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
    /* OR with analog pressure so triggers work with pressure mode on or off. */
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

    /* left stick directions, dominant axis only, with hysteresis */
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

/* Key for a new press, depending on who has the input. Menus and the console
 * get Enter/Escape/arrows; the game gets the bindable keys. */
static int pad_key_for(int b, int catchers)
{
    int menu = catchers & (KEYCATCH_UI | KEYCATCH_CGAME | KEYCATCH_CONSOLE | KEYCATCH_MESSAGE);

    /* Controls menu waiting for a key to bind (ui_shared.c sets the cvar):
     * every button is its game key, so any of them can be bound. START
     * still sends Escape, which cancels. */
    if ((catchers & KEYCATCH_UI) && Cvar_VariableIntegerValue("ui_ps3bindwait"))
        return pad_game_key[b];

    if (menu) {
        switch (b) {
        case PB_CROSS:  return K_ENTER;
        case PB_CIRCLE: return K_ESCAPE;
        case PB_SQUARE: return K_MOUSE1;    /* click at the pointer (right stick) */
        case PB_UP:     case PB_LS_UP:    return K_UPARROW;
        case PB_DOWN:   case PB_LS_DOWN:  return K_DOWNARROW;
        case PB_LEFT:   case PB_LS_LEFT:  return K_LEFTARROW;
        case PB_RIGHT:  case PB_LS_RIGHT: return K_RIGHTARROW;
        case PB_L1:     return K_PGUP;      /* console scrollback */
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
    /* PRE_L2/PRE_R2 read 0 unless pressure mode is on. */
    ioPadSetPressMode(0, PAD_PRESS_MODE_ON);

    memset(pad_down, 0, sizeof(pad_down));
    memset(pad_sent, 0, sizeof(pad_sent));
    memset(ps3_axis_prev, 0, sizeof(ps3_axis_prev));
    ps3_cursor_accum_x = ps3_cursor_accum_y = 0.0f;

    KBM_LoadConfig();
    KB_Init();
    Mouse_Init();

    ps3_log("[input] pad + upgraded USB keyboard + USB mouse initialized");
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
    qboolean osk_active = PS3_OSK_Active() ? qtrue : qfalse;

    KB_Frame(osk_active);
    Mouse_Frame(osk_active);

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

    catchers = Key_GetCatcher();
    in_menu = (catchers & (KEYCATCH_UI | KEYCATCH_CGAME)) ? 1 : 0;

    if (cur[PB_SELECT] && !pad_down[PB_SELECT]) {
        select_combo = 0;
        select_hold = 0;
        select_at = Sys_Milliseconds();
    }
    if (cur[PB_SELECT] && cur[PB_TRIANGLE] && !pad_down[PB_TRIANGLE]) {
        Com_QueueEvent(0, SE_KEY, K_CONSOLE, qtrue, 0, NULL);
        Com_QueueEvent(0, SE_KEY, K_CONSOLE, qfalse, 0, NULL);
        pad_down[PB_TRIANGLE] = 1;
        pad_sent[PB_TRIANGLE] = 0;
        select_combo = 1;
    }
    if (cur[PB_SELECT] && pad_down[PB_SELECT] && !select_combo && !select_hold &&
        Sys_Milliseconds() - select_at >= SELECT_HOLD_MS &&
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
                pad_repeat_at[b] = Sys_Milliseconds() + PAD_REPEAT_DELAY;
        } else if (pad_sent[b]) {
            Com_QueueEvent(0, SE_KEY, pad_sent[b], qfalse, 0, NULL);
            pad_sent[b] = 0;
            pad_repeat_at[b] = 0;
        }
        pad_down[b] = cur[b];
    }

    {
        int now = Sys_Milliseconds();

        for (b = 0; b < PB_COUNT; b++) {
            if (pad_down[b] && pad_repeat_at[b] && now >= pad_repeat_at[b]) {
                Com_QueueEvent(0, SE_KEY, pad_sent[b], qtrue, 0, NULL);
                pad_repeat_at[b] = now + PAD_REPEAT_RATE;
            }
        }
    }

    {
        int lx = (int)ps3_pad_data.ANA_L_H - STICK_CENTER;
        int ly = (int)ps3_pad_data.ANA_L_V - STICK_CENTER;
        int rx = (int)ps3_pad_data.ANA_R_H - STICK_CENTER;
        int ry = (int)ps3_pad_data.ANA_R_V - STICK_CENTER;
        int axis[4], engine_axis[4] = { 0, 1, 4, 3 };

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
    PS3_SetDefaultBind(K_JOY1,  "+moveup");     /* cross     jump */
    PS3_SetDefaultBind(K_JOY2,  "+movedown");   /* circle    crouch */
    PS3_SetDefaultBind(K_JOY3,  "+reload");     /* square */
    PS3_SetDefaultBind(K_JOY4,  "+activate");   /* triangle  use */
    PS3_SetDefaultBind(K_JOY5,  "weapprev");    /* L1 */
    PS3_SetDefaultBind(K_JOY6,  "weapnext");    /* R1 */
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
    PS3_SetDefaultBind(K_JOY7,  "+lockon");     /* L2        lock-on (cl_input.c) */
    PS3_SetDefaultBind(K_JOY8,  "+attack");     /* R2 */
    PS3_SetDefaultBind(K_JOY9,  "+sprint");     /* L3 */
    PS3_SetDefaultBind(K_JOY10, "weapalt");     /* R3        alt fire / scope */
    PS3_SetDefaultBind(K_JOY11, "notebook");    /* select */
    if (Cvar_VariableIntegerValue("in_ps3binds") < 4) {
        char *b = Key_GetBinding(K_JOY12);
        if (!b || !b[0] || !Q_stricmp(b, "+zoom"))
            Key_SetBinding(K_JOY12, "+kick");
        Cvar_Get("in_ps3binds", "0", CVAR_ARCHIVE);
        Cvar_Set("in_ps3binds", "4");
    }
    PS3_SetDefaultBind(K_SELECT_HOLD, "+zoom"); /* select held  binoculars */
    PS3_SetDefaultBind(K_JOY12, "+kick");       /* d-up */
    PS3_SetDefaultBind(K_JOY13, "+useitem");    /* d-down */
    PS3_SetDefaultBind(K_JOY14, "+leanleft");   /* d-left */
    PS3_SetDefaultBind(K_JOY15, "+leanright");  /* d-right */

    /* Default PC FPS keyboard & mouse binds (only fills unbound keys) */
    if (s_kbm_default_binds) {
        PS3_SetDefaultBind('w',          "+forward");
        PS3_SetDefaultBind('s',          "+back");
        PS3_SetDefaultBind('a',          "+moveleft");
        PS3_SetDefaultBind('d',          "+moveright");
        PS3_SetDefaultBind(K_SPACE,      "+moveup");
        PS3_SetDefaultBind(K_CTRL,       "+movedown");
        PS3_SetDefaultBind('c',          "+movedown");
        PS3_SetDefaultBind(K_SHIFT,      "+sprint");
        PS3_SetDefaultBind('r',          "+reload");
        PS3_SetDefaultBind('f',          "+activate");
        PS3_SetDefaultBind('q',          "+leanleft");
        PS3_SetDefaultBind('e',          "+leanright");
        PS3_SetDefaultBind('b',          "+zoom");
        PS3_SetDefaultBind('n',          "notebook");
        PS3_SetDefaultBind(K_TAB,        "notebook");
        PS3_SetDefaultBind('x',          "+useitem");
        PS3_SetDefaultBind('`',          "toggleconsole");
        PS3_SetDefaultBind(K_MOUSE1,     "+attack");
        PS3_SetDefaultBind(K_MOUSE2,     "weapalt");
        PS3_SetDefaultBind(K_MOUSE3,     "+kick");
        PS3_SetDefaultBind(K_MWHEELUP,   "weapprev");
        PS3_SetDefaultBind(K_MWHEELDOWN, "weapnext");
        PS3_SetDefaultBind('1',          "weaponbank 1");
        PS3_SetDefaultBind('2',          "weaponbank 2");
        PS3_SetDefaultBind('3',          "weaponbank 3");
        PS3_SetDefaultBind('4',          "weaponbank 4");
        PS3_SetDefaultBind('5',          "weaponbank 5");
        PS3_SetDefaultBind('6',          "weaponbank 6");
        PS3_SetDefaultBind('7',          "weaponbank 7");
        PS3_SetDefaultBind('8',          "weaponbank 8");
        PS3_SetDefaultBind('9',          "weaponbank 9");
        PS3_SetDefaultBind('0',          "weaponbank 10");
        PS3_SetDefaultBind(K_F5,         "savegame quicksave");
        PS3_SetDefaultBind(K_F9,         "loadgame quicksave");
    }

    Cvar_Set("cl_freelook", "1");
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
    ps3_log("IN_Init: default DS3 + PC KBM binds set");
}

void IN_Frame(void) {}

void IN_Shutdown(void) {}

void IN_Restart(void) {}
