#ifndef WHEEL_DIAG_H
#define WHEEL_DIAG_H
#include "soc.h"
/* AWD-1: shared by A2_XINZHI and A2 wheel; observation only. */
static inline bool WD_enabled(void)
{
    return g_current_branch == BRANCH_A2_XINZHI ||
           g_current_branch == BRANCH_A2_JIEKE_WHEEL;
}
void WD_event(unsigned page, uint16_t bits);
uint16_t WD_word(uint16_t *taken);
void WD_restore(uint16_t word, uint16_t taken);
void WD_slow(void);
void WD_begin(void);
void WD_current(float target);
void WD_mit(float target);
void WD_source(unsigned source);
void WD_encoder_age(uint32_t ticks, bool valid);
bool WD_pwm(void);
extern volatile uint8_t wd_writing;
extern volatile bool wd_calibrating, wd_calib_done;
extern volatile uint32_t wd_calib_epoch;
#endif
