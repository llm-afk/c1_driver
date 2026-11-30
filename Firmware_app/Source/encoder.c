#include "wheel_diag.h"
#include "encoder.h"
#include "com_can.h"
#include "util.h"
#include <string.h>
#include "motor_ctrl.h"
#include "flash_interface.h"


tEncoder Encoder = {
    .need_init = 20,
    .shadow_count = 0,
    .pll_pos = 0,
    .pll_vel = 0,
    .pll_kp = 2.0f * ENCODER_PLL_BANDWIDTH,
    .pll_ki = 0.25f * POW2(2.0f * ENCODER_PLL_BANDWIDTH),
    .snap_threshold = 4.0f * ENCODER_PLL_DT * ( 0.25f * POW2(2.0f * ENCODER_PLL_BANDWIDTH) ),
};

void ENCODER_init(void)
{
    memcpy(&Encoder.Config, (uint8_t*)(FLASH_BASE + ENCODER_CALIB_PAGE*FLASH_PAGE_SIZE), sizeof(tEncoderConfig));
    uint32_t crc = crc32((uint8_t*)&Encoder.Config, sizeof(tEncoderConfig)-4);

    if(crc != Encoder.Config.crc){
        
            /* Both locations invalid — reset to defaults */
            Encoder.Config.calib_valid = false;
            Encoder.Config.encoder_ex_offset = 0;
            Encoder.Config.encoder_offset = 0;
            for(int i=0; i<ENCODER_OFFSET_LUT_NUM; i++){
                Encoder.Config.encoder_offset_lut[i] = 0;
            }
        }
}

static void save_encoder_config(void)
{
    // Erase 2 pages because 1040 bytes exceeds the 1024 byte FLASH_PAGE_SIZE
    FI_flash_erase_page(ENCODER_CALIB_PAGE);
    FI_flash_erase_page(ENCODER_CALIB_PAGE + 1);
    
    // Program
    Encoder.Config.crc = crc32((uint8_t*)&Encoder.Config, sizeof(tEncoderConfig)-4);
    FI_flash_write((uint8_t*)(FLASH_BASE + ENCODER_CALIB_PAGE * FLASH_PAGE_SIZE), (uint8_t*)&Encoder.Config, sizeof(tEncoderConfig));
}

void ENCODER_calib_start(void)
{
    wd_calibrating = true;
    wd_calib_epoch++;
    wd_calib_done = false;
    WD_event(7,16);
    // 每次重新开始校准时，清空上一次可能的磁铁丢失报错
    if(ERROR_IS_SET(ERR_ENC_MISSING)) 
    {
        ERROR_CLR(ERR_ENC_MISSING);
    }

    // Reset calib result
    Encoder.Config.calib_valid = false;
    Encoder.Config.encoder_reverse = 0;
    Encoder.Config.encoder_offset = 0;
    for(int i=0; i<ENCODER_OFFSET_LUT_NUM; i++){
        Encoder.Config.encoder_offset_lut[i] = 0;
    }
    
    Encoder.Calib.calib_step = 0;
}

void ENCODER_calib_end(void)
{
    if (!wd_calib_done) WD_event(7,8);
    wd_calib_epoch++;
    wd_calibrating = false;
    // 故意留空：如果校准失败报错了，让红灯一直挂着，直到下次重新校准
}

/* Signed travel of the same shaft over the same interval, in encoder counts.
 * Accept 50..150% of expected travel; a fixed load angle cancels out. */
static bool calib_travel_matches(int expected, int measured)
{
    return expected != 0 && 2 * ABS(measured - expected) <= ABS(expected);
}

void ENCODER_calib_loop(float dt)
{
    static int count_raw_start;
    static int prev_raw, prev_ref, tracking_ok, tracking_total;
    static int32_t in_max = 0;
    static int32_t in_min = 16383;
    static int32_t ex_max = 0;
    static int32_t ex_min = 16383;
    
    const float time = 10.24f;
    const float phase_delta = MOTOR_POLE_PAIRS * M_2PI * dt / time;
    const float sample_time_delta = time / (float)(MOTOR_POLE_PAIRS * SAMPLES_PER_PPAIR);

    const float t = (float)Encoder.Calib.loop_count * dt;
    const float voltage = g_encoder_calib_current * MOTOR_PHASE_R;
    
    switch(Encoder.Calib.calib_step){
        case 0: // Init
            Encoder.Calib.phase_set = 0;
            Encoder.Calib.loop_count = 0;
            tracking_ok = tracking_total = 0;
            in_max = 0;
            in_min = 16383;
            ex_max = 0;
            ex_min = 16383;
            Encoder.Calib.calib_step ++;
            break;

        case 1: // Lock
            MC_modulate((voltage * t / 2.0f), 0, Encoder.Calib.phase_set);
            if (t >= 2.0f){
                count_raw_start = Encoder.raw;
                Encoder.Calib.calib_step ++;
            }
            break;
            
        case 2: // cw find direction
            Encoder.Calib.phase_set += phase_delta;
            MC_modulate(voltage, 0, Encoder.Calib.phase_set);
            if(Encoder.Calib.phase_set >= 2.0f * M_2PI){
                int diff = Encoder.raw - count_raw_start;
                if (diff > +ENCODER_CPR_DIV) {
                    diff -= ENCODER_CPR;
                } else if (diff < -ENCODER_CPR_DIV) {
                    diff += ENCODER_CPR;
                }

                if (diff < 0) {
                    if (Encoder.Config.encoder_reverse) {
                        Encoder.Config.encoder_reverse = 0;
                    } else {
                        Encoder.Config.encoder_reverse = 1;
                    }
                }
                
                Encoder.Calib.phase_set = 0;
                Encoder.Calib.calib_step ++;
            }
            break;
            
        case 3: // CW dumy
            Encoder.Calib.phase_set += phase_delta;
            MC_modulate(voltage, 0, Encoder.Calib.phase_set);
            if(Encoder.Calib.phase_set >= M_2PI){
                Encoder.Calib.phase_set = 0;
                Encoder.Calib.loop_count = 0;
                Encoder.Calib.sample_count = 0;
                Encoder.Calib.next_sample_time = 0;
                Encoder.Calib.calib_step ++;
            }
            break;

        case 4: // CW loop
            if(Encoder.Calib.sample_count < (MOTOR_POLE_PAIRS * SAMPLES_PER_PPAIR)){
                if(t >= Encoder.Calib.next_sample_time){
                    Encoder.Calib.next_sample_time += sample_time_delta;
                    
                    int count_ref = (Encoder.Calib.phase_set * ENCODER_CPR_F) / (M_2PI * (float)MOTOR_POLE_PAIRS);
                    int error = Encoder.raw - count_ref;
                    error += ENCODER_CPR * (error<0);
                    Encoder.Calib.errors[Encoder.Calib.sample_count] = error;

                    /* Same field phase one electrical turn apart, after direction calibration. */
                    if (Encoder.Calib.sample_count % SAMPLES_PER_PPAIR == 0) {
                        if (Encoder.Calib.sample_count != 0) {
                            int travel = Encoder.raw - prev_raw;
                            if (travel > ENCODER_CPR_DIV) travel -= ENCODER_CPR;
                            else if (travel < -ENCODER_CPR_DIV) travel += ENCODER_CPR;
                            tracking_ok += calib_travel_matches(count_ref - prev_ref, travel);
                            tracking_total++;
                        }
                        prev_raw = Encoder.raw;
                        prev_ref = count_ref;
                    }
                    
                    Encoder.Calib.sample_count ++;
                }
                
                Encoder.Calib.phase_set += phase_delta;
            }else{
                Encoder.Calib.sample_count --;
                Encoder.Calib.loop_count = 0;
                Encoder.Calib.calib_step ++;
                break;
            }
            MC_modulate(voltage, 0, Encoder.Calib.phase_set);
            break;
            
        case 5: // CW dumy
            if(Encoder.Calib.loop_count > (0.5f/dt)){
                Encoder.Calib.loop_count = 0;
                Encoder.Calib.calib_step ++;
                break;
            }
            Encoder.Calib.phase_set += phase_delta;
            MC_modulate(voltage, 0, Encoder.Calib.phase_set);
            break;
        
        case 6: // CCW dumy
            if(Encoder.Calib.loop_count > (0.5f/dt)){
                Encoder.Calib.loop_count = 0;
                Encoder.Calib.next_sample_time = 0;
                Encoder.Calib.calib_step ++;
                break;
            }
            Encoder.Calib.phase_set -= phase_delta;
            MC_modulate(voltage, 0, Encoder.Calib.phase_set);
            break;
        
        case 7: // CCW loop
            if(Encoder.Calib.sample_count >= 0){
                if(t > Encoder.Calib.next_sample_time){
                    Encoder.Calib.next_sample_time += sample_time_delta;
                    
                    int count_ref = (Encoder.Calib.phase_set * ENCODER_CPR_F) / (M_2PI * (float)MOTOR_POLE_PAIRS);
                    int error = Encoder.raw - count_ref;
                    error += ENCODER_CPR * (error<0);
                    Encoder.Calib.errors[Encoder.Calib.sample_count] = (Encoder.Calib.errors[Encoder.Calib.sample_count] + error) / 2;

                    Encoder.Calib.sample_count --;
                }
                
                Encoder.Calib.phase_set -= phase_delta;
            }else{
                Encoder.Calib.calib_step ++;
                break;
            }
            MC_modulate(voltage, 0, Encoder.Calib.phase_set);
            break;
            
        case 8: // Calculate
            {
                /* Tolerate occasional sticking/catch-up: require 70% matching intervals. */
                if (tracking_total == 0 || 10 * tracking_ok < 7 * tracking_total ||
                    (in_max - in_min) < ENCODER_CPR_DIV ||
                    (g_current_branch != BRANCH_A2_JIEKE_WHEEL && (ex_max - ex_min) < ENCODER_CPR_DIV)) {
                    COM_CAN_report_err(ERR_ENC_MISSING);
                    Encoder.Config.calib_valid = false;
                    Encoder.Calib.calib_step = 9;
                    break;
                }

                // Calculate average offset
                int64_t moving_avg = 0;
                for(int i = 0; i<(MOTOR_POLE_PAIRS * SAMPLES_PER_PPAIR); i++){
                    moving_avg += Encoder.Calib.errors[i];
                }
                Encoder.Config.encoder_offset = moving_avg/(MOTOR_POLE_PAIRS * SAMPLES_PER_PPAIR);
                
                //DEBUG("ENCODER_OFFSET: %d\n", Encoder.Config.encoder_offset);
                
                // FIR and map measurements to lut
                int window = SAMPLES_PER_PPAIR;
                int lut_offset = Encoder.Calib.errors[0] * ENCODER_OFFSET_LUT_NUM / ENCODER_CPR;
                
                int total_samples = MOTOR_POLE_PAIRS * SAMPLES_PER_PPAIR;
                
                for(int i = 0; i < ENCODER_OFFSET_LUT_NUM; i++){
                    // 1. Calculate fractional center index
                    float center_f = (float)i * total_samples / ENCODER_OFFSET_LUT_NUM;
                    int center_i = (int)center_f;
                    float frac = center_f - center_i;
                    
                    int64_t moving_avg_floor = 0;
                    int64_t moving_avg_ceil = 0;
                    
                    // 2. Compute sliding window sum for floor and ceil positions
                    for(int j = (-window)/2; j < (window)/2; j++){
                        int idx1 = center_i + j;
                        int idx2 = center_i + 1 + j;
                        
                        // Robust bounds wrapping for any array size
                        while(idx1 < 0) idx1 += total_samples;
                        while(idx1 >= total_samples) idx1 -= total_samples;
                        
                        while(idx2 < 0) idx2 += total_samples;
                        while(idx2 >= total_samples) idx2 -= total_samples;
                        
                        moving_avg_floor += Encoder.Calib.errors[idx1];
                        moving_avg_ceil  += Encoder.Calib.errors[idx2];
                    }
                    
                    // 3. Linear interpolation
                    float avg_floor_f = (float)moving_avg_floor / window;
                    float avg_ceil_f  = (float)moving_avg_ceil / window;
                    int64_t moving_avg = (int64_t)(avg_floor_f * (1.0f - frac) + avg_ceil_f * frac);
                    
                    // 4. Map to final LUT index with robust wrapping
                    int lut_index = lut_offset + i;
                    while(lut_index >= ENCODER_OFFSET_LUT_NUM) {
                        lut_index -= ENCODER_OFFSET_LUT_NUM;
                    }
                    while(lut_index < 0) {
                        lut_index += ENCODER_OFFSET_LUT_NUM;
                    }
                    
                    Encoder.Config.encoder_offset_lut[lut_index] = moving_avg - Encoder.Config.encoder_offset;
                }

                ERROR_CLR(ERR_ENC_CALIB);
                SW_ERROR_RESET();
                Encoder.Config.calib_valid = true;
                
                save_encoder_config();
                wd_calib_done = true;
                WD_event(7,4);
                
                MC_set_state(MCS_IDLE);
                Encoder.Calib.calib_step ++;
            }
            break;

        default:
            break;
    }
    
    // Update extents for missing magnet detection
    if(Encoder.raw > in_max) in_max = Encoder.raw;
    if(Encoder.raw < in_min) in_min = Encoder.raw;
    
    int32_t ex_raw = ENCODER_EX_read();
    if(ex_raw >= 0) {
        if(ex_raw > ex_max) ex_max = ex_raw;
        if(ex_raw < ex_min) ex_min = ex_raw;
    }

    Encoder.Calib.loop_count ++;
}

static bool mt6816_parity_valid(uint16_t data)
{
    data ^= data >> 8;
    data ^= data >> 4;
    data ^= data >> 2;
    data ^= data >> 1;
    return (data & 1u) == 0u;
}

/* Raw-angle validation: a 100-count/50-us hard travel bound plus a
 * speed-dependent prediction gate. Estimate speed only from accepted raw
 * samples, independently of the control PLL and of the other encoder.
 * Use elapsed time for auxiliary (2 kHz) and extra calibration reads.
 * SysTick and TIMER0 both run at 120 MHz on this board. */
#define MT6816_MAX_STEP_COUNTS     100u
#define MT6816_NOISE_COUNTS        10u
#define MT6816_STEP_TICKS          (TIMER0_CLK_MHz * 50u)
#define MT6816_SPEED_MARGIN        0.3f
#define MT6816_SPEED_FILTER_TICKS  (TIMER0_CLK_MHz * 500u)
#define MT6816_ACCEL_TIME_TICKS    (TIMER0_CLK_MHz * 20000u)
#define MT6816_HALF_TURN_TICKS     ((ENCODER_CPR_DIV * MT6816_STEP_TICKS + \
                                   MT6816_MAX_STEP_COUNTS - 1u) / MT6816_MAX_STEP_COUNTS)
/* At this cap both maximum travel and acceleration uncertainty cover
 * half a turn. Recovery must not depend on the configured noise floor. */
#define MT6816_MAX_AGE_TICKS       ((MT6816_ACCEL_TIME_TICKS > 2u * MT6816_HALF_TURN_TICKS) \
                                  ? MT6816_ACCEL_TIME_TICKS : 2u * MT6816_HALF_TURN_TICKS)

typedef struct {
    int32_t angle;
    int32_t candidate;
    uint32_t timestamp;
    uint32_t age_ticks;
    float step_velocity;          /* signed counts per 50 us */
    int32_t speed_delta;
    uint32_t speed_ticks;
    bool speed_valid;
} tMT6816Filter;

static int32_t mt6816_filter_sample(tMT6816Filter *filter, uint16_t data,
                                   uint32_t timestamp, bool primary)
{
    /* SysTick is a 24-bit down-counter. Accumulate across rejected reads
     * so a lost frame cannot make the next real displacement look too big. */
    uint32_t elapsed = (filter->timestamp - timestamp) & 0x00FFFFFFu;
    filter->timestamp = timestamp;
    if (elapsed >= MT6816_MAX_AGE_TICKS - filter->age_ticks) {
        filter->age_ticks = MT6816_MAX_AGE_TICKS;
    } else {
        filter->age_ticks += elapsed;
    }

    if (!mt6816_parity_valid(data)) {
        if (primary && WD_enabled()) {
            WD_event(6,4096);
        }
        if (filter->angle < 0) filter->candidate = -1;
        return filter->angle;
    }

    int32_t angle = data >> 2;
    if (filter->angle < 0 && filter->candidate < 0) {
        /* Do not let a single first frame establish the startup position. */
        filter->candidate = angle;
        filter->age_ticks = 0;
        return -1;
    }

    int32_t previous = filter->angle < 0 ? filter->candidate : filter->angle;
    int32_t delta = angle - previous;
    if (delta > ENCODER_CPR_DIV) delta -= ENCODER_CPR;
    else if (delta < -ENCODER_CPR_DIV) delta += ENCODER_CPR;

    /* Absolute travel bound; the age cap keeps this product below 2^32. */
    int32_t limit = (int32_t)((filter->age_ticks * MT6816_MAX_STEP_COUNTS +
                              MT6816_STEP_TICKS - 1u) / MT6816_STEP_TICKS);
    if (limit < 1) limit = 1;
    if (ABS(delta) > limit) {
        if (primary && WD_enabled()) {
            WD_event(6,2048);
        }
        if (filter->angle < 0) {
            filter->candidate = angle;
            filter->age_ticks = 0;
        }
        return filter->angle;
    }

    if (filter->speed_valid) {
        float periods = (float)filter->age_ticks / MT6816_STEP_TICKS;
        float prediction = filter->step_velocity * periods;
        float residual = (float)delta - prediction;
        while (residual > ENCODER_CPR_DIV) residual -= ENCODER_CPR;
        while (residual < -ENCODER_CPR_DIV) residual += ENCODER_CPR;

        /* Assume 0 -> maximum speed in 20 ms. Include the 0.5-ms speed
         * estimator lag and acceleration during the observation gap.
         * Noise is an angle allowance, not a rate scaled by sample time. */
        const float accel_step = (float)(MT6816_MAX_STEP_COUNTS * MT6816_STEP_TICKS) /
                                 MT6816_ACCEL_TIME_TICKS;
        const float lag_periods = (float)MT6816_SPEED_FILTER_TICKS / MT6816_STEP_TICKS;
        float allowance = MT6816_NOISE_COUNTS + MT6816_SPEED_MARGIN * fabsf(prediction) +
                          accel_step * periods * (lag_periods + 0.5f * periods);
        if (fabsf(residual) > allowance) {
            if (primary && WD_enabled()) {
                WD_event(6,1024);
            }
            return filter->angle;
        }
    }

    /* Nothing above this point may update speed from a rejected sample.
     * A long gap can hide complete turns, so reseed speed from subsequent
     * accepted short-interval samples instead of an ambiguous delta. */
    if (filter->age_ticks >= MT6816_HALF_TURN_TICKS) {
        if (primary && WD_enabled()) {
            WD_event(6,512);
        }
        filter->speed_valid = false;
        filter->step_velocity = 0.0f;
        filter->speed_delta = 0;
        filter->speed_ticks = 0;
    } else if (filter->age_ticks > 0u) {
        if (filter->speed_valid) {
            float measured_step = (float)delta * MT6816_STEP_TICKS / filter->age_ticks;
            measured_step = CLAMP(measured_step, -(float)MT6816_MAX_STEP_COUNTS,
                                 (float)MT6816_MAX_STEP_COUNTS);
            float alpha = (float)filter->age_ticks /
                          (MT6816_SPEED_FILTER_TICKS + filter->age_ticks);
            filter->step_velocity += alpha * (measured_step - filter->step_velocity);
        } else {
            /* Seed over 0.5 ms: a few counts between near-simultaneous
             * calibration reads must not masquerade as a high speed. */
            filter->speed_delta += delta;
            filter->speed_ticks += filter->age_ticks;
            if (filter->speed_ticks >= MT6816_SPEED_FILTER_TICKS) {
                float seed = (float)filter->speed_delta * MT6816_STEP_TICKS / filter->speed_ticks;
                filter->step_velocity = CLAMP(seed, -(float)MT6816_MAX_STEP_COUNTS,
                                             (float)MT6816_MAX_STEP_COUNTS);
                filter->speed_valid = true;
                filter->speed_delta = 0;
                filter->speed_ticks = 0;
            }
        }
    }

    filter->angle = angle;
    filter->age_ticks = 0;
    return angle;
}

int32_t ENCODER_EX_read(void)
{
    static tMT6816Filter filter = { -1, -1, 0, 0, 0.0f, 0, 0, false };
    uint16_t data[2];
    uint16_t sample_data;
    
    EX_NCS_RESET();
    spi_i2s_data_transmit(SPI2, 0x8300);
    while(RESET == spi_i2s_flag_get(SPI2, SPI_FLAG_RBNE));
    data[0] = spi_i2s_data_receive(SPI2);
    EX_NCS_SET();
    
    EX_NCS_RESET();
    spi_i2s_data_transmit(SPI2, 0x8400);
    while(RESET == spi_i2s_flag_get(SPI2, SPI_FLAG_RBNE));
    data[1] = spi_i2s_data_receive(SPI2);
    EX_NCS_SET();
    
    sample_data = ((data[0] & 0x00FF) << 8) | (data[1] & 0x00FF);
    
    return mt6816_filter_sample(&filter, sample_data, get_timestamp(), false);
}

int32_t ENCODER_read(void)
{
    static tMT6816Filter filter = { -1, -1, 0, 0, 0.0f, 0, 0, false };
    uint16_t data[2];
    uint16_t sample_data;
    
    ENC_NCS_RESET();
    spi_i2s_data_transmit(SPI0, 0x8300);
    while(RESET == spi_i2s_flag_get(SPI0, SPI_FLAG_RBNE));
    data[0] = spi_i2s_data_receive(SPI0);
    ENC_NCS_SET();
    
    ENC_NCS_RESET();
    spi_i2s_data_transmit(SPI0, 0x8400);
    while(RESET == spi_i2s_flag_get(SPI0, SPI_FLAG_RBNE));
    data[1] = spi_i2s_data_receive(SPI0);
    ENC_NCS_SET();
    
    sample_data = ((data[0] & 0x00FF) << 8) | (data[1] & 0x00FF);
    
    int32_t result = mt6816_filter_sample(&filter, sample_data, get_timestamp(), true);
    if (WD_enabled()) WD_encoder_age(filter.age_ticks, result >= 0);
    return result;
}
float raw_rad_data = 0.0f;
	int init_in;
	uint16_t init_ex;
	uint16_t init_in_offset;
	uint16_t init_ex_offset;
int raw_encoder = 0;
float Real_Velocity;
#define VEL_AVERAGE_FILTER_NUM 32
float vel_vec[VEL_AVERAGE_FILTER_NUM] = {0.0f};
float Velocity_Filtered;


#include <stdint.h>
#include <math.h>

// --- ?????????? ---
#define ENCODER_RESOLUTION 16384 
#define TWO_PI 6.28318530718f 
#define US_TO_S_FACTOR 1000000.0f 

// --- ---- ---
// ????????(????)
#define MAX_PHYSICAL_SPEED_RADS 1000000.0f 

// --- ?????? ---
#define MAF_FILTER_SIZE 32 

// --- ?????? ---
static uint16_t last_position = 0;
static float speed_history[MAF_FILTER_SIZE] = {0.0f};
static uint8_t history_index = 0; 
static uint8_t sample_count = 0; 
static uint8_t is_first_call = 1;


/**
 * @brief ?14???????????????????? (rad/s)
 *
 * @param current_position ??????????? (0 ~ 16383)
 * @param delta_time_us ???????????????? (??,us)
 * @return float ?????? (rad/s),???? [-MAX_PHYSICAL_SPEED_RADS, +MAX_PHYSICAL_SPEED_RADS] ???
 */
float get_angular_velocity_rads_v3(uint16_t current_position, int64_t delta_time_us) {
    
    // 1. ??????
    if (is_first_call) {
        last_position = current_position;
        is_first_call = 0;
        return 0.0f; 
    }

    // 2. ?????????
    if (delta_time_us <= 0) {
        return 0.0f; 
    }
    
    float delta_time_s = (float)delta_time_us / US_TO_S_FACTOR;

    // 3. ??????? (?P),????????
    int32_t delta_position;
    delta_position = (int32_t)current_position - last_position; 
    const int32_t half_resolution = ENCODER_RESOLUTION / 2;
    
    if (delta_position > half_resolution) {
        delta_position -= ENCODER_RESOLUTION;
    } else if (delta_position < -half_resolution) {
        delta_position += ENCODER_RESOLUTION;
    }
    
    
    // 4. ??????? (Raw Angular Velocity) (rad/s)
    float raw_angular_velocity = ((float)delta_position / ENCODER_RESOLUTION) * (TWO_PI / delta_time_s);

    
    // 5. ?? ??:??????/???
    // ??????,???????????????
    float limited_raw_velocity = raw_angular_velocity;
    
    if (limited_raw_velocity > MAX_PHYSICAL_SPEED_RADS) {
        limited_raw_velocity = MAX_PHYSICAL_SPEED_RADS;
    } else if (limited_raw_velocity < -MAX_PHYSICAL_SPEED_RADS) {
        limited_raw_velocity = -MAX_PHYSICAL_SPEED_RADS;
    }
    // ?????????????????????????????

    
    // 6. ???? (Moving Average Filter)
    
    // A. ????????
    speed_history[history_index] = limited_raw_velocity;
    
    // B. ?????????
    history_index = (history_index + 1) % MAF_FILTER_SIZE;
    if (sample_count < MAF_FILTER_SIZE) {
        sample_count++;
    }

    // C. ?????
    float speed_sum = 0.0f;
    for (uint8_t i = 0; i < sample_count; i++) {
        speed_sum += speed_history[i];
    }
    
    float filtered_angular_velocity = speed_sum / sample_count;

    // 7. ???????
    last_position = current_position;
    
    return filtered_angular_velocity;
}
//int16_t multi_test = 0;

// int32_t Get_Multi_Turns(){
//	int16_t Multi_Turns;

//	uint16_t Mech_Angle_Err = IN_ENCODER_OFFSET;
//	uint16_t Mech_Angle_Side_Err = EX_ENCODER_OFFSET;
//	uint16_t encoder_two = ENCODER_EX_read();
//	int encoder_one = Encoder.raw;
//	uint16_t Mech_Angle = encoder_one;
//	static bool init_multi = true;
//	uint16_t  Mech_Differ = -(65535 - (((encoder_one << 2) - (Mech_Angle_Err << 2)) -  ((encoder_two << 2) - (Mech_Angle_Side_Err << 2))));
//	if((uint16_t)((encoder_one << 2) - (Mech_Angle_Err << 2)) >= 55535){
//		Mech_Differ -= 800;
//	}
//	if((uint16_t)((encoder_one << 2) - (Mech_Angle_Err << 2)) <= 10000){
//		Mech_Differ += 800;
//	}					

//	int16_t Multi_Turns_1 = (Mech_Differ <= 32767 ) ? floor(((uint32_t)Mech_Differ * 18) / 65536) : floor(((uint32_t)Mech_Differ * 18) / 65536) - 18;

//	
//	if(1){
//		init_in_offset = IN_ENCODER_OFFSET;
//		init_ex_offset = EX_ENCODER_OFFSET;
//		init_in = Encoder.raw;
//		init_ex = encoder_two;
//		Multi_Turns = (Mech_Differ <= 32767 ) ? floor(((uint32_t)Mech_Differ * 18) / 65536) : floor(((uint32_t)Mech_Differ * 18) / 65536) - 18;
//	}
// 	return multi_test;
// }

//int32_t multi_turn_check_111 = 0;
//bool init_multi = true;


//int32_t Multi_Turns;

void multi_encoder(void)
{
    // 计算上电零点偏移
    static uint16_t init = 0;
    static float pos_fast_offset = 0.0f; // 转子上电瞬间相对零点的偏移(rad)

    if(init == 0)
    {
        int32_t in_off = IN_ENCODER_OFFSET;
        int32_t ex_off = EX_ENCODER_OFFSET;
        int32_t ex_raw = ENCODER_EX_read();
        if (ex_raw < 0) return;
        
        if (ODObjs.polarity) {
            ex_raw = ENCODER_CPR - 1 - ex_raw;
            ex_off = ENCODER_CPR - 1 - ex_off;
        }
        
        int16_t enc_err_config = (in_off - ex_off) << 2;
        int16_t enc_err_mes = (Encoder.raw - ex_raw) << 2;
        int16_t enc_err = enc_err_mes - enc_err_config;  
        
        pos_fast_offset = enc_err / ((((float)g_multi_sec_gear - (float)g_multi_pri_gear) / (float)g_multi_sec_gear) * 65536.0f) * M_2PI; // 计算出转子上电瞬间相对零点的偏移
        if (g_current_branch == BRANCH_A2_JIEKE_WHEEL) {
            /* Keep the startup offset within one output revolution. */
            pos_fast_offset = fmodf_pos(pos_fast_offset, M_2PI * g_gear_ratio);
        }
        init = 1;
    }

    // 计算角度增量
    static int16_t enc_degree_last = 0;
    int16_t enc_degree_delta = 0;
    static int64_t enc_degree_fast_sum = 0;
    static uint16_t flag = 0;
    if(flag == 0)
    {
        enc_degree_last = Encoder.count_in_cpr;
        flag = 1;
    }
    enc_degree_delta = Encoder.count_in_cpr - enc_degree_last;
    if(enc_degree_delta > ENCODER_CPR_DIV) enc_degree_delta -= ENCODER_CPR;
    else if(enc_degree_delta < -ENCODER_CPR_DIV) enc_degree_delta += ENCODER_CPR;
    enc_degree_fast_sum += enc_degree_delta;
    if (g_current_branch == BRANCH_A2_JIEKE_WHEEL) {
        /* Reduce integer counts BEFORE conversion to float (wheel ratio: 5:1). */
        const int32_t counts_per_turn = (int32_t)(ENCODER_CPR * g_gear_ratio);
        if (enc_degree_fast_sum >= counts_per_turn) enc_degree_fast_sum -= counts_per_turn;
        else if (enc_degree_fast_sum < 0) enc_degree_fast_sum += counts_per_turn;
    }
    enc_degree_last = Encoder.count_in_cpr;
    
    raw_rad_data = (pos_fast_offset + (enc_degree_fast_sum / (float)ENCODER_CPR * M_2PI)) / g_gear_ratio;
    if (g_current_branch == BRANCH_A2_JIEKE_WHEEL && raw_rad_data >= M_2PI) {
        raw_rad_data -= M_2PI;
    }
}


//int encoder_count = 0;



// int32_t in_encoder_turns = 0;
// int32_t ex_encoder_turns = 0;
void ENCODER_loop(void)
{
	// encoder_count ++;
//	if(encoder_count > 10){
//		return;
//	}
//
    int32_t raw = ENCODER_read();
    if (raw < 0) return;
    Encoder.raw = raw;
    if (Encoder.Config.encoder_reverse) {
        Encoder.raw = ENCODER_CPR - 1 - Encoder.raw;
    }
    
    /* Linearization */
    int n     = ENCODER_BITS - CALIB_LUT_BITS;
    int off_1 = Encoder.Config.encoder_offset_lut[(Encoder.raw)>>n];                              // lookup table lower entry
    int off_2 = Encoder.Config.encoder_offset_lut[((Encoder.raw>>n)+1)%ENCODER_OFFSET_LUT_NUM];   // lookup table higher entry
    int off_interp = off_1 + ((off_2 - off_1)*(Encoder.raw - ((Encoder.raw>>n)<<n))>>n);          // Interpolate between lookup table entries
    
    int count = Encoder.raw - off_interp - Encoder.Config.encoder_offset;
    
    /*  Wrap in ENCODER_CPR */
    while (count > ENCODER_CPR)
        count -= ENCODER_CPR;
    while (count < 0)
        count += ENCODER_CPR;
    
    Encoder.count_in_cpr = count;
    
    if(Encoder.need_init){
        Encoder.count_in_cpr_prev = Encoder.count_in_cpr;
        Encoder.pll_pos = Encoder.count_in_cpr;
        Encoder.pll_vel = 0;
        
        Encoder.need_init --;
        
        multi_encoder();
        return;
    }
		multi_encoder();
//ex_encoder_turns = Get_Multi_Turns();
//in_encoder_turns = multi_turn_check_111;
    /* Delta count */
    int delta_count = Encoder.count_in_cpr - Encoder.count_in_cpr_prev;
    Encoder.count_in_cpr_prev = Encoder.count_in_cpr;
    while(delta_count > +ENCODER_CPR_DIV) delta_count -= ENCODER_CPR;
    while(delta_count < -ENCODER_CPR_DIV) delta_count += ENCODER_CPR;

    // Run pll (for now pll is in units of encoder counts)
    // Predict current pos
    Encoder.pll_pos += ENCODER_PLL_DT * Encoder.pll_vel;
    // Discrete phase detector: 不用 floorf，避免浮点精度在整数边界 ±1 跳变
    float delta_pos = (float)Encoder.count_in_cpr - Encoder.pll_pos;
    while(delta_pos > +ENCODER_CPR_DIV) delta_pos -= ENCODER_CPR_F;
    while(delta_pos < -ENCODER_CPR_DIV) delta_pos += ENCODER_CPR_F;
    // PLL feedback
    if (WD_enabled() && MC_get_state() == MCS_OPERATION &&
        WD_pwm() && fabsf(delta_pos)*MOTOR_POLE_PAIRS > (30.0f*16384.0f/360.0f)) WD_event(6,256);
    Encoder.pll_pos += ENCODER_PLL_DT * Encoder.pll_kp * delta_pos;
    while(Encoder.pll_pos > ENCODER_CPR) Encoder.pll_pos -= ENCODER_CPR_F;
    while(Encoder.pll_pos < 0          ) Encoder.pll_pos += ENCODER_CPR_F;
    Encoder.pll_vel += ENCODER_PLL_DT * Encoder.pll_ki * delta_pos;
    
    // Align delta-sigma on zero to prevent jitter
    if (ABS(Encoder.pll_vel) < Encoder.snap_threshold) {
        Encoder.pll_vel = 0.0f;
    }
//		Velocity_Filtered = get_angular_velocity_rads_v3(Encoder.raw, 500);
    /* Outputs from Encoder for Controller */
    Encoder.shadow_count += delta_count;
    Encoder.phase = Encoder.pll_pos * M_2PI * MOTOR_POLE_PAIRS / ENCODER_CPR_F;
    Encoder.vel = Encoder.pll_vel;
    Encoder.phase_vel = Encoder.vel * M_2PI * MOTOR_POLE_PAIRS / ENCODER_CPR_F;
	  Velocity_Filtered = Encoder.vel * M_2PI / ENCODER_CPR_F / g_gear_ratio;   // PLL速度
//	  Velocity_Filtered = get_angular_velocity_rads_v3(Encoder.raw, 50) / g_gear_ratio;


    // {
    //     float v_raw = Encoder.vel * M_2PI / ENCODER_CPR_F / g_gear_ratio;
    //     static float vf_lp = 0.0f;
    //     vf_lp += ENCODER_VEL_LP_BW * ENCODER_PLL_DT * (v_raw - vf_lp);
    //     Velocity_Filtered = vf_lp;
    // }
}


void SmoothTransition(
    double t, 
    double T, 
    double q_start, 
    double q_offset, 
    double *q, 
    double *qd
) {
    // 1. ??????????? q_final
    // q_final = q_start + q_offset
    double q_final = q_start + q_offset; 
    
    // 2. ??????????
    if (t >= T) {
        *q = q_final;
        *qd = 0.0;
        return;
    }
    
    // 3. ???????? t
    if (t <= 0.0) {
        *q = q_start;
        *qd = 0.0;
        return;
    }

    // --- ???? ---
    const double pi = M_PI; // M_PI ??? math.h ?
    double delta_q = q_final - q_start; // ??? (rad)
    double ratio = t / T;               // ????? t/T (0?1)
    
    // ????
    *q = q_start + delta_q * 0.5 * (1.0 - cos(pi * ratio));
    
    // ????
    // ??: cos(pi*ratio) ???? -sin(pi*ratio) * (pi/T),
    // ?? 1 - cos(...) ???? +sin(pi*ratio) * (pi/T)
    *qd = delta_q * 0.5 * (pi / T) * sin(pi * ratio);
}


typedef struct {
    double time_current;  // t: ???? (s)
    double time_total;    // T: ????? (s)
    double q_start;       // q0: ????????? (rad)
    double q_offset;      // q1_offset: ????/?? (rad)
} MotionInput;

/**
 * @brief 2. ???????? (TrajectorySetpoint)
 * ???????????
 */
typedef struct {
    double position;    // q: ???????? (rad)
    double velocity;    // qd: ???????? (rad/s)
} TrajectorySetpoint;


/**
 * @brief ????????????????
 * * @param input ????????????
 * @return TrajectorySetpoint ?????????????
 */
TrajectorySetpoint SmoothTransition_Struct(const MotionInput *input) {
    
    TrajectorySetpoint output;
    
    // 1. ??????????? q_final
    // q_final = q_start + q_offset
    double q_final = input->q_start + input->q_offset; 
    
    // 2. ??????????
    if (input->time_current >= input->time_total) {
        output.position = q_final;
        output.velocity = 0.0;
        return output;
    }
    
    // 3. ???????? t (??????)
    if (input->time_current <= 0.0) {
        output.position = input->q_start;
        output.velocity = 0.0;
        return output;
    }

    // --- ???? ---
    double delta_q = q_final - input->q_start; // ??? (rad)
    double ratio = input->time_current / input->time_total; // ????? t/T (0?1)
    
    // ????: q = q_start + delta_q * 0.5 * (1 - cos(pi * ratio))
    output.position = input->q_start + delta_q * 0.5 * (1.0 - cos(M_PI * ratio));
    
    // ????: qd = delta_q * 0.5 * (pi / T) * sin(pi * ratio)
    output.velocity = delta_q * 0.5 * (M_PI / input->time_total) * sin(M_PI * ratio);
    
    return output;
}

// ----------------------------------------------------------------------------
// General Slip Check for Dual Encoder (16-bit Abstracted)
// ----------------------------------------------------------------------------
// uint16_t ENCODER_slip_check(float tolerance_rad)
// {
//     // Skip check if not using dual encoder branches
//     if(g_current_branch == BRANCH_UNKNOWN) {
//         return 0;
//     }

//     // Skip check if encoder is not calibrated (magnets might not be installed or aligned)
//     if(!Encoder.Config.calib_valid) {
//         return 0;
//     }

//     // Abstract 14-bit MT6816 data to 16-bit space, casting floats to uint16_t first
//     uint16_t in_16b = (uint16_t)((Encoder.raw & 0x3FFF) << 2);
//     uint16_t ex_16b = (uint16_t)(((uint16_t)EX_ENCODER_VALUE & 0x3FFF) << 2);
    
//     uint16_t offset_in_16b = (uint16_t)((IN_ENCODER_OFFSET & 0x3FFF) << 2);
//     uint16_t offset_ex_16b = (uint16_t)((EX_ENCODER_OFFSET & 0x3FFF) << 2);

//     // Calculate nominal mismatch from saved EEPROM offsets (perfect rigid relationship at zero)
//     // Formula: (P_s * IN - P_r * EX) mod 65536
//     uint16_t nom_mismatch = (uint16_t)((uint32_t)g_multi_pri_gear * offset_in_16b - 
//                                        (uint32_t)g_multi_sec_gear * offset_ex_16b);

//     // Calculate current mismatch from real-time raw values
//     uint16_t cur_mismatch = (uint16_t)((uint32_t)g_multi_pri_gear * in_16b - 
//                                        (uint32_t)g_multi_sec_gear * ex_16b);

//     // Difference (signed 16-bit automatically handles wraparound)
//     int16_t diff = (int16_t)(cur_mismatch - nom_mismatch);

//     // Calculate threshold based on physical inner shaft radians
//     // diff represents error: 1 count of in_16b gives g_multi_pri_gear counts of diff.
//     // diff_thresh = (TOLERANCE_RAD / 2PI) * 65536 * g_multi_pri_gear
//     int32_t diff_thresh = (int32_t)((tolerance_rad / M_2PI) * 65536.0f * (float)g_multi_pri_gear);

//     // Clamp threshold to prevent Nyquist limit overflow silent failures
//     if (diff_thresh > 28000) {
//         diff_thresh = 28000; 
//     }

//     if(abs((int)diff) > diff_thresh){
//         //return ERR_ENC_SLIP;
//     }

//     return 0;
// }
