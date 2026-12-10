#ifndef WINTER_TCS_H_
#define WINTER_TCS_H_

#include <stdint.h>
#include <stdbool.h>

#define WINTER_MAGIC_0 0x57 /* 'W' */
#define WINTER_MAGIC_1 0x54 /* 'T' */

typedef struct {
    uint8_t mode;            /* 0 = Normal, 1 = Winter */
    uint8_t tcs_sensitivity; /* 0..100 */
    uint8_t max_current_pct; /* 10..100 */
    uint8_t ramp_pct;        /* 10..100 */
} winter_tcs_config_t;

void WinterTCS_handle_packet(const uint8_t *data, unsigned int len);
int16_t WinterTCS_limit_iq(int16_t iq, int32_t erpm, bool is_brake);
float WinterTCS_get_throttle_scale(void);
float WinterTCS_get_min_ramp_time(void);
bool WinterTCS_is_active(void);
void WinterTCS_set_mode(uint8_t mode);
uint8_t WinterTCS_toggle(void);

#endif /* WINTER_TCS_H_ */
