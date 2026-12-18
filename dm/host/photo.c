// Photo mode: a free camera that flies anywhere and turns all the way round (yaw, pitch, roll, zoom), the world paused, the HUD gone, for screenshots.
//   Sword / Shield 1.3.2 (loader.c galar_photo_patch). Each frame the main 3D view's update calls main+0x607670 (view camera, active camera): it copies the active
//   camera's world transform (rotation quaternion x y z w at +0xa0, position at +0xb0, w 1), near / far (+0xc8 / +0xcc), vertical field of view in radians (+0xd0) and
//   aspect (+0xd4) into the view's camera, then builds the view (the inverse of that transform), projection and view-projection from them (checked 12-17 by running
//   the function under unicorn: a quaternion turning 90 degrees about Y gives the standard rotation matrix, the camera looking down -Z, Y up). loader.c sends that one
//   call (main+0x6033a4) here: while photo mode is on and the view is the main one, the function gets a copy of the active camera with the free camera's transform
//   and field of view, so the game itself makes every matrix from it (culling, shadows, the frame generation's guidance read the same view) and its own camera, the
//   one the player steers, is never written: leaving photo mode puts the picture back where it was.
// Controls, while it is on (any controller, or the touch controls' sticks and buttons; the game gets no input meanwhile):
//   left stick: fly forwards / backwards, sideways · right stick: look · ZR / ZL: up / down · R / L: roll · D-pad up / down: zoom in / out ·
//   D-pad left / right: slower / faster · A: pause / play the world · X: HUD · Y: screenshot · stick click: back to the game's view · B: leave
// The world pauses through the game's frame step (the step word, main+0x203eeb8, which every frame's update moves the world by): 20 µs a frame while paused, so
//   animations, Pokémon and the weather stand still while the picture keeps drawing. It needs the step pin or the 60 fps patch (the word in use); the game's own
//   fixed-60 scheduler reads another entry, so there photo mode runs with the world moving
#include "dm.h"
#include "dm_input.h"
#include <math.h>
#include <stdatomic.h>
#include <sys/uio.h>
#include <unistd.h>

uint64_t now_ns(void);
int dm_zone_indoor(void);                                         // loader.c: 1 in a room, a cave or the Battle Tower, 0 outside, -1 not known yet
void dm_input_raw(uint64_t *buttons, int32_t ax[4]);           // hle_hid.c: held buttons and sticks from every source
extern _Atomic int dm_input_mute;                               // hle_hid.c: the game reads an idle controller while set
extern _Atomic uint64_t dm_input_hold;                          // hle_hid.c: buttons kept from the game until let go
extern _Atomic int dm_hide_ui __attribute__((weak));            // touch_menu.c (Android): no ui2d layout drawn
void front_note(const char *key) __attribute__((weak));         // android_main.c: a translated one-line note over the game
void dm_photo_front_shot(void) __attribute__((weak));           // android_main.c: a clean screenshot, as − and Y
extern int dm_step_pinned; extern uint8_t *dm_step_word;        // loader.c: whether the game's step is the step word

_Atomic int dm_photo;               // on / off (the menu's Quick page, − and B)
static _Atomic int g_avail;         // the hook is in (loader.c), so photo mode can be offered
static _Atomic int g_freeze = 1;    // pause the world while on (A toggles; on at each entry)
static _Atomic int g_reinit;        // take the game's camera again at the next frame
static int g_hud_before;            // the HUD's state before photo mode, put back after

typedef void (*viewcam_fn)(void *view_cam, const void *cam);
static viewcam_fn g_orig;
static uint8_t *g_base;             // main's base (Sword / Shield 1.3.2)
static uint32_t *g_stepw;           // the game's step word, NULL where the world cannot be paused
static _Atomic uint32_t g_step_saved;   // its value before the pause, 0 while not paused
enum { STEP_PAUSED_NS = 20000 };

// the free camera (game thread only)
static struct { int init; float pos[3], yaw, pitch, roll, fov, fov0, near, fly, speed_mul, start[3], range; uint64_t t, armed, prev; } C;

int dm_photo_available(void) { return atomic_load(&g_avail); }
int dm_photo_can_pause(void) { return g_stepw != NULL; }

static void step_pause(int on) {
    if (!g_stepw) return;
    if (on) {
        uint32_t cur = __atomic_load_n(g_stepw, __ATOMIC_RELAXED);
        if (cur == STEP_PAUSED_NS) return;
        atomic_store(&g_step_saved, cur);
        dm_guest_write_prepare(g_stepw, 4); __atomic_store_n(g_stepw, STEP_PAUSED_NS, __ATOMIC_RELAXED);
    } else {
        uint32_t s = atomic_exchange(&g_step_saved, 0);
        if (!s) return;
        dm_guest_write_prepare(g_stepw, 4); __atomic_store_n(g_stepw, s, __ATOMIC_RELAXED);
    }
}
// nvn_frame.c vstep_tick: while the world is paused the step word is ours; it writes its own again after (its last value forgotten)
int dm_photo_step_hold(void) { return atomic_load(&g_step_saved) != 0; }

void dm_photo_set(int on) {
    on = on ? 1 : 0;
    if (on && !atomic_load(&g_avail)) { if (front_note) front_note("photo-none"); return; }
    if (atomic_exchange(&dm_photo, on) == on) return;
    if (on) {
        atomic_store(&g_reinit, 1); atomic_store(&g_freeze, 1);
        if (&dm_hide_ui) { g_hud_before = atomic_load(&dm_hide_ui); atomic_store(&dm_hide_ui, 1); }
        atomic_store(&dm_input_mute, 1);
        if (front_note) front_note(g_stepw ? "photo-on" : "photo-on-moving");
        LOG("[photo] on%s", g_stepw ? "" : " (the world keeps moving: the fixed-60 scheduler has no step word to pause)");
    } else {
        step_pause(0);
        { uint64_t b; int32_t a[4]; dm_input_raw(&b, a); atomic_store(&dm_input_hold, b); }   // (the B that left, still held, does not reach the game)
        atomic_store(&dm_input_mute, 0);
        if (&dm_hide_ui) atomic_store(&dm_hide_ui, g_hud_before);
        if (front_note) front_note("photo-off");
        LOG("[photo] off");
    }
}
int dm_photo_get(void) { return atomic_load(&dm_photo); }

// ---- quaternions (x y z w) ----
static void q_mul(const float a[4], const float b[4], float o[4]) {
    float x = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1], y = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
          z = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3], w = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
    o[0] = x; o[1] = y; o[2] = z; o[3] = w;
}
static void q_axis(float ax, float ay, float az, float ang, float o[4]) { float s = sinf(ang * 0.5f); o[0] = ax * s; o[1] = ay * s; o[2] = az * s; o[3] = cosf(ang * 0.5f); }
static void q_rot(const float q[4], const float v[3], float o[3]) {   // v rotated by q
    float t[3] = { 2 * (q[1] * v[2] - q[2] * v[1]), 2 * (q[2] * v[0] - q[0] * v[2]), 2 * (q[0] * v[1] - q[1] * v[0]) };
    o[0] = v[0] + q[3] * t[0] + (q[1] * t[2] - q[2] * t[1]); o[1] = v[1] + q[3] * t[1] + (q[2] * t[0] - q[0] * t[2]); o[2] = v[2] + q[3] * t[2] + (q[0] * t[1] - q[1] * t[0]);
}
// the camera's rotation: yaw about the world's up (Y), then pitch about the camera's right (X), then roll about its view axis (Z)
static void cam_quat(float o[4]) {
    float qy[4], qp[4], qr[4], t[4];
    q_axis(0, 1, 0, C.yaw, qy); q_axis(1, 0, 0, C.pitch, qp); q_axis(0, 0, 1, C.roll, qr);
    q_mul(qy, qp, t); q_mul(t, qr, o);
}
static float stick(int32_t v) { float f = v / 32767.0f; float a = fabsf(f); if (a < 0.12f) return 0; f = (a - 0.12f) / 0.88f * (f < 0 ? -1.0f : 1.0f); return f * fabsf(f); }   // dead zone, then a curve for fine moves

static void cam_from_game(const uint8_t *cam) {
    float q[4], p[3], f[3]; const float fwd[3] = { 0, 0, -1 };
    memcpy(q, cam + 0xa0, 16); memcpy(p, cam + 0xb0, 12);
    float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]); if (!(n > 0.5f && n < 2.0f)) { q[0] = q[1] = q[2] = 0; q[3] = 1; n = 1; }
    for (int i = 0; i < 4; i++) q[i] /= n;
    q_rot(q, fwd, f);
    C.yaw = atan2f(-f[0], -f[2]); C.pitch = asinf(f[1] < -1 ? -1 : f[1] > 1 ? 1 : f[1]); C.roll = 0;
    memcpy(C.pos, p, 12); memcpy(C.start, p, 12);
    memcpy(&C.fov0, cam + 0xd0, 4); if (!(C.fov0 > 0.05f && C.fov0 < 3.0f)) C.fov0 = 0.8f;
    C.fov = C.fov0;
    // the world's scale from the near plane (0.1 in a scene in metres, 10 in one in centimetres): 40 near planes a second at full stick outdoors, and at most 1500 from where
    //   photo mode began (about the area the game has loaded around the player; past it the ground is not there to look at)
    memcpy(&C.near, cam + 0xc8, 4); if (!(C.near > 1e-4f && C.near < 1e3f)) C.near = 0.1f;
    //   Indoors (a room, a cave: dm_zone_indoor) 12.5 near planes a second, 4 m/s: 40 (12.8 m/s) went through a stadium lobby's back wall in 2 s (phone, 12-17)
    C.fly = dm_zone_indoor() == 1 ? 12.5f : 40.0f;
    C.range = 1500.0f * C.near; C.speed_mul = 1.0f;
    C.init = 1;
    float far; memcpy(&far, cam + 0xcc, 4);
    LOG("[photo] camera taken from the game: at (%.2f, %.2f, %.2f), yaw %.1f°, pitch %.1f°, field of view %.1f°, near %.3f, far %.1f (speed %.2f a second, range %.0f)",
        (double)p[0], (double)p[1], (double)p[2], (double)(C.yaw * 57.29578f), (double)(C.pitch * 57.29578f), (double)(C.fov0 * 57.29578f), (double)C.near, (double)far, (double)(C.fly * C.near), (double)C.range);
}

// one frame of the free camera: input, then the transform written into the copy the game builds its view from
static void cam_step(uint8_t *cam) {
    uint64_t t = now_ns();
    if (atomic_exchange(&g_reinit, 0) || !C.init) {
        cam_from_game(cam); C.t = t; uint64_t b; int32_t a[4]; dm_input_raw(&b, a); C.prev = b; C.armed = 0;   // (buttons held on entry count only once let go)
    }
    float dt = (t - C.t) / 1e9f; C.t = t; if (dt < 0 || dt > 0.1f) dt = 0.1f;
    uint64_t b; int32_t a[4]; dm_input_raw(&b, a);
    C.armed |= ~b; uint64_t down = b & ~C.prev & C.armed; C.prev = b;
    if (down & DM_BTN_B) { dm_photo_set(0); return; }
    if (down & (DM_BTN_LS | DM_BTN_RS)) { cam_from_game(cam); }
    if (down & DM_BTN_A) { int f = !atomic_load(&g_freeze); atomic_store(&g_freeze, f); if (front_note && g_stepw) front_note(f ? "photo-paused" : "photo-playing"); }
    if ((down & DM_BTN_X) && &dm_hide_ui) atomic_store(&dm_hide_ui, !atomic_load(&dm_hide_ui));
    if ((down & DM_BTN_Y) && dm_photo_front_shot) dm_photo_front_shot();
    if (down & DM_BTN_LEFT) C.speed_mul = fmaxf(C.speed_mul * 0.5f, 1.0f / 16);
    if (down & DM_BTN_RIGHT) C.speed_mul = fminf(C.speed_mul * 2.0f, 16.0f);
    step_pause(atomic_load(&g_freeze));

    // zoom: the field of view from 5° to 120°, slower turns while zoomed in
    if (b & DM_BTN_UP) C.fov *= expf(-1.2f * dt);
    if (b & DM_BTN_DOWN) C.fov *= expf(1.2f * dt);
    C.fov = fminf(fmaxf(C.fov, 0.0873f), 2.094f);
    float look = 2.2f * fminf(1.0f, C.fov / C.fov0 + 0.15f);
    C.yaw -= stick(a[2]) * look * dt;
    C.pitch += stick(a[3]) * look * dt; C.pitch = fminf(fmaxf(C.pitch, -1.55f), 1.55f);
    if (b & DM_BTN_R) C.roll -= 1.0f * dt;
    if (b & DM_BTN_L) C.roll += 1.0f * dt;
    if (C.roll > 3.14159f) C.roll -= 6.28318f;
    if (C.roll < -3.14159f) C.roll += 6.28318f;

    float q[4]; cam_quat(q);
    const float fx[3] = { 0, 0, -1 }, rx[3] = { 1, 0, 0 }; float fw[3], rt[3]; q_rot(q, fx, fw); q_rot(q, rx, rt);
    float sp = C.fly * C.near * C.speed_mul * dt, mf = stick(a[1]), ms = stick(a[0]), mu = ((b & DM_BTN_ZR) ? 1.0f : 0) - ((b & DM_BTN_ZL) ? 1.0f : 0);
    for (int i = 0; i < 3; i++) C.pos[i] += (fw[i] * mf + rt[i] * ms) * sp;
    C.pos[1] += mu * sp;
    {   float d[3] = { C.pos[0] - C.start[0], C.pos[1] - C.start[1], C.pos[2] - C.start[2] }, l = sqrtf(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        if (l > C.range) for (int i = 0; i < 3; i++) C.pos[i] = C.start[i] + d[i] * (C.range / l); }

    memcpy(cam + 0xa0, q, 16);
    float p4[4] = { C.pos[0], C.pos[1], C.pos[2], 1.0f }; memcpy(cam + 0xb0, p4, 16);
    memcpy(cam + 0xd0, &C.fov, 4);
}

// ---- Sword / Shield 1.3.2 ----
static int peek(uint64_t a, void *o, size_t n) { struct iovec l = { o, n }, r = { (void *)(uintptr_t)a, n }; return a && process_vm_readv(getpid(), &l, 1, &r, 1, 0) == (ssize_t)n; }
// the main 3D view's camera (as loader.c galar_cam_viewproj: graphics system → render-pipeline holder → render manager → main render view → its camera)
static int galar_main_view_cam(uint64_t *v) {
    uint64_t S, X, M, RV;
    return peek((uint64_t)(uintptr_t)(g_base + 0x26365b8), &S, 8) && peek(S + 0x88, &X, 8) && peek(X + 0x58, &M, 8) && peek(M + 0x160, &RV, 8) && peek(RV + 0x128, v, 8);
}
// called from the game in place of main+0x607670 (loader.c galar_photo_patch), on the game's thread, once per view each frame
void dm_photo_galar_viewcam(void *view_cam, const void *cam) {
    uint64_t mv;
    if (!atomic_load(&dm_photo) || !cam || !galar_main_view_cam(&mv) || mv != (uint64_t)(uintptr_t)view_cam) { g_orig(view_cam, cam); return; }
    _Alignas(16) uint8_t c[0x100]; memcpy(c, cam, sizeof c);   // (the function reads the active camera up to +0xff only)
    cam_step(c);
    g_orig(view_cam, atomic_load(&dm_photo) ? c : cam);
}
void dm_photo_galar_install(uint8_t *base, void *orig, uint32_t *step_word) {
    g_base = base; g_orig = (viewcam_fn)orig; g_stepw = step_word; atomic_store(&g_avail, 1);
}
