#include "winter_tcs.h"
#include "main.h"
#include <stdlib.h>

/* Default: Normal mode until ESP32-C3 sends Winter preset (or set mode=1 for Winter by default) */
static volatile winter_tcs_config_t g_cfg = {
    .mode = 0,
    .tcs_sensitivity = 70,
    .max_current_pct = 60,
    .ramp_pct = 40
};

/* Traction Control state (integer math, safe for FOC loop) */
static uint32_t last_sample_ms = 0;
static int32_t  prev_abs_erpm  = 0;
static int32_t  tcs_scale_q10  = 1024; /* 1024 = 100% torque */

void WinterTCS_handle_packet(const uint8_t *data, unsigned int len) {
    if (len < 6) {
        return;
    }
    if (data[0] != WINTER_MAGIC_0 || data[1] != WINTER_MAGIC_1) {
        return;
    }

    uint8_t mode = data[2] ? 1 : 0;
    uint8_t sens = data[3] > 100 ? 100 : data[3];
    uint8_t cur  = data[4] < 10 ? 10 : (data[4] > 100 ? 100 : data[4]);
    uint8_t ramp = data[5] < 10 ? 10 : (data[5] > 100 ? 100 : data[5]);

    g_cfg.mode            = mode;
    g_cfg.tcs_sensitivity = sens;
    g_cfg.max_current_pct = cur;
    g_cfg.ramp_pct        = ramp;

    if (!mode || sens == 0) {
        tcs_scale_q10 = 1024;
    }
}

bool WinterTCS_is_active(void) {
    return g_cfg.mode != 0;
}

void WinterTCS_set_mode(uint8_t mode) {
    g_cfg.mode = mode ? 1 : 0;
    if (!g_cfg.mode || g_cfg.tcs_sensitivity == 0) {
        tcs_scale_q10 = 1024;
    }
}

uint8_t WinterTCS_toggle(void) {
    WinterTCS_set_mode(g_cfg.mode ? 0 : 1);
    return g_cfg.mode;
}

float WinterTCS_get_throttle_scale(void) {
    if (!g_cfg.mode) {
        return 1.0f;
    }
    return (float)g_cfg.max_current_pct / 100.0f;
}

float WinterTCS_get_min_ramp_time(void) {
    if (!g_cfg.mode) {
        return 0.0f;
    }
    /* ramp_pct=100 -> 0.2s, ramp_pct=10 -> 1.55s */
    return 0.2f + (float)(100 - g_cfg.ramp_pct) * 0.015f;
}

int16_t WinterTCS_limit_iq(int16_t iq, int32_t erpm, bool is_brake) {
    if (!g_cfg.mode || g_cfg.tcs_sensitivity == 0 || is_brake || iq <= 0) {
        tcs_scale_q10 = 1024;
        return iq;
    }

    uint32_t now = HAL_GetTick();
    int32_t abs_erpm = abs(erpm);

    if (now - last_sample_ms >= 5) {
        last_sample_ms = now;
        int32_t d_erpm = abs_erpm - prev_abs_erpm;
        prev_abs_erpm = abs_erpm;

        /* Threshold per 5ms: sensitivity 100 -> 40 ERPM, sensitivity 10 -> 220 ERPM */
        int32_t slip_thresh = 240 - ((int32_t)g_cfg.tcs_sensitivity * 2);
        if (slip_thresh < 35) {
            slip_thresh = 35;
        }

        if (d_erpm > slip_thresh && abs_erpm > 300) {
            /* Wheelspin detected: cut torque to ~25% immediately */
            tcs_scale_q10 = 256;
        } else {
            /* Smooth recovery (~200ms back to 100%) */
            if (tcs_scale_q10 < 1024) {
                tcs_scale_q10 += 20;
                if (tcs_scale_q10 > 1024) {
                    tcs_scale_q10 = 1024;
                }
            }
        }
    }

    if (tcs_scale_q10 < 1024) {
        int32_t limited = ((int32_t)iq * tcs_scale_q10) >> 10;
        return (int16_t)limited;
    }

    return iq;
}
