#include "wheel_diag.h"
#include "motor_ctrl.h"
#include "encoder.h"
#include "util.h"
#include <math.h>

volatile uint8_t wd_writing;
volatile bool wd_calibrating, wd_calib_done;
volatile uint32_t wd_calib_epoch;
static volatile uint16_t events[8];
static volatile uint8_t source = 7, gains;
static volatile float baseline, override_iq, iq_error, phase_sum;
static volatile bool baseline_valid, derived_valid, age_valid;
static volatile uint32_t age_ticks;
static uint8_t slot;
static const uint8_t schedule[16] = {0,1,2,3,0,4,5,6,0,1,2,3,0,4,5,7};

bool WD_pwm(void)
{
    const uint32_t mask = TIMER_CHCTL2_CH0EN | TIMER_CHCTL2_CH0NEN |
        TIMER_CHCTL2_CH1EN | TIMER_CHCTL2_CH1NEN | TIMER_CHCTL2_CH2EN | TIMER_CHCTL2_CH2NEN;
    return (TIMER_CCHP(TIMER0) & TIMER_CCHP_POEN) && (TIMER_CHCTL2(TIMER0) & mask) == mask;
}
void WD_event(unsigned page, uint16_t bits)
{
    if (!WD_enabled()) return;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    events[page] |= bits;
    __set_PRIMASK(irq);
}
void WD_source(unsigned value)
{
    if (WD_enabled()) source = value;
}
void WD_encoder_age(uint32_t ticks, bool valid)
{
    age_ticks = ticks;
    age_valid = valid;
}
void WD_begin(void)
{
    static uint32_t last;
    static bool previous;
    if (!WD_enabled()) return;
    uint32_t now = get_timestamp();
    bool active = MC_get_state() == MCS_OPERATION && WD_pwm();
    if (active && previous && ((last-now)&0xFFFFFFu) > 12000u) WD_event(4,1);
    previous = active;
    last = now;
    derived_valid = false;
    if (!active) baseline_valid = false;
}
void WD_mit(float target)
{
    if (!WD_enabled()) return;
    baseline = target;
    baseline_valid = isfinite(target);
    source = 1;
    gains = (isfinite(MotorControl.Kp) && MotorControl.Kp != 0 ? 4 : 0) |
            (isfinite(MotorControl.Kd) && MotorControl.Kd != 0 ? 2 : 0) |
            (isfinite(MotorControl.current_mit) && MotorControl.current_mit != 0 ? 1 : 0);
}
void WD_current(float target)
{
    if (!WD_enabled()) return;
    bool active = WD_pwm();
    phase_sum = fabsf(MotorControl.Ia + MotorControl.Ib + MotorControl.Ic);
    iq_error = fabsf(target - MotorControl.iq_filtered);
    override_iq = target - baseline;
    derived_valid = active && baseline_valid && source != 2;
    if (derived_valid && fabsf(override_iq) > 0.01f) WD_event(4,16);
    if (active && iq_error > 20) WD_event(4,2);
    if (active && phase_sum > 8) WD_event(6,64);
    if (isfinite(MotorControl.current_set) && target != MotorControl.current_set) WD_event(4,4);
    if (!isfinite(Encoder.phase) || !isfinite(Encoder.phase_vel) ||
        !isfinite(MotorControl.raw_vel) || !isfinite(target) ||
        !isfinite(MotorControl.id_filtered) || !isfinite(MotorControl.iq_filtered)) WD_event(6,8);
}
/* Reserved signed endpoints: invalid, negative overflow, positive overflow. */
static uint16_t quant(float value, unsigned bits, float scale, bool sign, bool valid)
{
    unsigned mask = (1u << bits)-1;
    int max = sign ? (1 << (bits-1))-2 : (int)mask-2;
    int min = sign ? -max : 0;
    if (!valid || !isfinite(value)) return sign ? 1u << (bits-1) : mask;
    value /= scale;
    if (value > max) return sign ? max+1 : mask-1;
    if (value < min) return sign ? ((min-1)&mask) : mask;
    return ((int)(value + (value >= 0 ? 0.5f : -0.5f))) & mask;
}
uint16_t WD_word(uint16_t *taken)
{
    unsigned page = schedule[slot];
    slot = (slot+1)&15;
    bool pwm = WD_pwm();
    bool current = (MotorControl.enabled_loop & ENABLED_LOOP_CURRENT) != 0;
    float sign = ODObjs.polarity ? -1.0f : 1.0f;
    uint16_t v = 0;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    *taken = events[page];
    events[page] = 0;
    __set_PRIMASK(irq);
    switch(page) {
    case 0: {
        unsigned src = MC_get_state() == MCS_ENCODER_CALIB ? 5 :
            (!pwm ? 0 : source);
        v = (quant(sign*MotorControl.iq_target,8,1,true,pwm&&current)<<5) |
            (src<<2) | (pwm?2:0) | current; break;
    }
    case 1:
        v = (quant(MotorControl.id_filtered,7,2,true,true)<<6) |
            quant(sign*MotorControl.PID_Iq.integral,6,4,true,true); break;
    case 2:
        v = (quant(MotorControl.mod_d,6,1.0f/32,true,pwm)<<7) |
            quant(sign*MotorControl.mod_q,7,1.0f/64,true,pwm); break;
    case 3:
        v = (quant(MotorControl.BusVoltage,7,1,false,true)<<6) |
            quant((float)age_ticks/120000.0f,6,0.5f,false,age_valid); break;
    case 4:
        v = (quant(sign*override_iq,8,2,true,pwm&&current&&derived_valid)<<5); break;
    case 5:
        v = (quant(iq_error,7,2,false,pwm&&current)<<6) |
            quant(phase_sum,6,1,false,pwm&&current); break;
    case 7:
        v = (ODObjs.polarity?4096:0) | (Encoder.Config.encoder_reverse?2048:0) |
            (Encoder.Config.calib_valid?1024:0) | ((uint16_t)gains<<7); break;
    default: break;
    }
    return (page<<13) | v | *taken;
}
void WD_restore(uint16_t word, uint16_t taken) { WD_event(word>>13,taken); }
void WD_slow(void)
{
    static uint32_t tick;
    if (!WD_enabled() || get_ms_since(tick)<100) return;
    tick = get_tick();
    uint32_t epoch = wd_calib_epoch;
    if (wd_calibrating || !Encoder.Config.calib_valid) return;
    uint32_t expected = Encoder.Config.crc;
    uint32_t actual = crc32((uint8_t*)&Encoder.Config,sizeof(tEncoderConfig)-4);
    if (epoch == wd_calib_epoch && !wd_calibrating && Encoder.Config.calib_valid &&
        expected == Encoder.Config.crc && actual != expected) WD_event(7,1);
}
