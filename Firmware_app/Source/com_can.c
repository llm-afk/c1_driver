#include "wheel_diag.h"
#include "com_can.h"
#include "od.h"
#include "dfu.h"
#include "util.h"
#include "fifo_buffer.h"
#include "eeprom_emul.h"

// 断联保护时间戳（定义在motor_ctrl.c）
extern uint32_t g_disconnect_tick;

volatile  const char version_hxb[] = "VER:1.0.5";

static uint8_t mNodeID;
static uint16_t mHeartBeatProducerTime;
 uint16_t mHeartBeatConsumerTime;

static t_fifo_buffer rx_fifo[1];
static t_fifo_buffer tx_fifo[1];
static t_fifo_buffer report_fifo[1];
static uint8_t rx_buffer[RX_FIFO_BUFFER_SIZE];
static uint8_t tx_buffer[TX_FIFO_BUFFER_SIZE];
static uint8_t report_buffer[REPORT_FIFO_BUFFER_SIZE];

static uint32_t mHeartbeatProducerTick = 0;
 uint32_t mHeartbeatConsumerTick = 0;

static void parse_frame(CanFrame *frame);
static inline void send_to_host_or_enqueue(CanFrame *tx_frame);

void COM_CAN_init(void)
{

    fifoBuf_init(rx_fifo, rx_buffer, RX_FIFO_BUFFER_SIZE);
    fifoBuf_init(tx_fifo, tx_buffer, TX_FIFO_BUFFER_SIZE);
    fifoBuf_init(report_fifo, report_buffer, REPORT_FIFO_BUFFER_SIZE);

    mNodeID = ODObjs.node_id;
    mHeartBeatProducerTime = ODObjs.heartbeat_producer_time;
    mHeartBeatConsumerTime = ODObjs.heartbeat_consumer_time;
    
    SOC_can_init(ODObjs.can_baudrate, ODObjs.data_baudrate);
}

void COM_CAN_plot_value(float v1, float v2)
{
    CanFrame tx_frame;
    tx_frame.id = MSG_ID_PLOT + mNodeID;
    float_to_data(v1, &tx_frame.data[0]);
    float_to_data(v2, &tx_frame.data[4]);
    tx_frame.dlc = 8;
    send_to_host_or_enqueue(&tx_frame);
}

void COM_CAN_report_frame(CanFrame *frame)
{
    frame->id += mNodeID;
    fifoBuf_putData(report_fifo, frame, sizeof(CanFrame));
}

void COM_CAN_report_err(tErrorCode err)
{
    // Stop motor
    if(MC_get_state() != MCS_IDLE){
        SOC_pwm_disable();
        MC_set_state(MCS_IDLE);
    }

    SW_ERROR_SET();

    if(ERROR_IS_SET(err)){
        return;
    }

    ENTER_CRITICAL();

    ERROR_SET(err);

    // Report error code
    CanFrame tx_frame;
    tx_frame.id = MSG_ID_EMERGENCY + mNodeID;
    tx_frame.dlc = 8;
    for(int i=0; i<8; i++){
        tx_frame.data[i] = 0;
    }
    *(uint16_t*)&tx_frame.data[0] = ERROR_CODE;
    fifoBuf_putData(report_fifo, &tx_frame, sizeof(CanFrame));

    EXIT_CRITICAL();
}

void COM_CAN_report_bootup(void)
{
    CanFrame tx_frame;
    tx_frame.id = MSG_ID_HEARTBEAT + mNodeID;
    tx_frame.dlc = 1;
    tx_frame.data[0] = 0;
    fifoBuf_putData(report_fifo, &tx_frame, sizeof(CanFrame));
}

void COM_CAN_loop(void)
{
    CanFrame frame;

    WD_slow();
    // Rx loop
    if(fifoBuf_getData(rx_fifo, &frame, sizeof(CanFrame))){
        parse_frame(&frame);
    }

    // Tx loop
    if(fifoBuf_getUsed(tx_fifo) && !SOC_can_is_tx_busy()){
        fifoBuf_getData(tx_fifo, &frame, sizeof(CanFrame));
        SOC_can_transmit(&frame);
    }

    // Report loop
    if(fifoBuf_getUsed(report_fifo) && !SOC_can_is_tx_busy()){
        fifoBuf_getData(report_fifo, &frame, sizeof(CanFrame));
        SOC_can_transmit(&frame);
    }

    // Heartbeat consumer loop
    if(mHeartBeatConsumerTime && mHeartbeatConsumerTick){
        if(get_ms_since(mHeartbeatConsumerTick) >= mHeartBeatConsumerTime){
            mHeartbeatConsumerTick = 0;
            COM_CAN_report_err(ERR_HEARTBEAT_TIMEOUT);
        }
    }

    // Heartbeat producer loop
    if(mHeartBeatProducerTime){
        if(get_ms_since(mHeartbeatProducerTick) >= mHeartBeatProducerTime){
            mHeartbeatProducerTick = get_tick();

            // Send heartbeat
            CanFrame tx_frame;
            tx_frame.id = MSG_ID_HEARTBEAT + mNodeID;
            tx_frame.dlc = 1;
            tx_frame.data[0] = 0x05;
            send_to_host_or_enqueue(&tx_frame);
        }
    }
}

static inline void send_to_host_or_enqueue(CanFrame *tx_frame)
{
    if(SOC_can_transmit(tx_frame)){
        if (fifoBuf_getFree(tx_fifo) < sizeof(CanFrame)) WD_event(6,1);
        fifoBuf_putData(tx_fifo, tx_frame, sizeof(CanFrame));
    }
}
uint32_t dfu_expected_crc = 0;
uint32_t dfu_actual_crc = 0;

static void send_mit_feedback(CanFrame *frame)
{
    if (!WD_enabled()) {
        frame->dlc = 16;
        if (ERROR_CODE) { frame->dlc = 20; *(uint16_t*)&frame->data[16] = ERROR_CODE; }
        send_to_host_or_enqueue(frame);
        return;
    }
    uint16_t taken, word = WD_word(&taken), error = ERROR_CODE;
    frame->dlc = 20;
    frame->data[16] = error;
    frame->data[17] = error >> 8;
    frame->data[18] = word;
    frame->data[19] = word >> 8;
    if (SOC_can_transmit(frame) != 0) {
        if (fifoBuf_getFree(tx_fifo) >= sizeof(*frame)) fifoBuf_putData(tx_fifo, frame, sizeof(*frame));
        else { WD_restore(word,taken); WD_event(6,1); }
    }
}

static void parse_frame(CanFrame *frame)
{
    switch(GET_MSG_ID(frame->id)){
        case MSG_ID_SYNC:
            if(frame->dlc == 0){
                MC_target_sync();
            }
            break;
        
        case MSG_ID_HEARTBEAT:
            // heartbeat consumer
            if(mHeartBeatConsumerTime){
                if(GET_NODE_ID(frame->id) == 0 && frame->dlc == 1 && frame->data[0]){
                    mHeartbeatConsumerTick = get_tick();
                }
            }
            break;

        case MSG_ID_SDO_CLI:
            if(GET_NODE_ID(frame->id) == mNodeID && frame->dlc == 8) {
                uint8_t cs = frame->data[0];
                uint16_t idx = *(uint16_t*)&frame->data[1];
                uint8_t *data = &frame->data[4];

                frame->data[0] = CS_ERR;
                				 if(idx == 0x2012){
									WD_event(7,2);
                                    MotorControl.current_mit =  *(float*)&frame->data[4];
								}
                if(cs == CS_R){
                    frame->data[0] = OD_read(idx, data);
                }else if(cs == CS_W_1){
                    frame->data[0] = OD_write_1(idx, data);
                }else if(cs == CS_W_2){
                    frame->data[0] = OD_write_2(idx, data);
                }else if(cs == CS_W_4){
                    frame->data[0] = OD_write_4(idx, data);
                }
                
                frame->id = MSG_ID_SDO_SRV + mNodeID;
                
                send_to_host_or_enqueue(frame);
            }
            break;

        case MSG_ID_RPDO_1:
            if(GET_NODE_ID(frame->id) != mNodeID) break;
            MC_pdo_profile_position(*(float*)&frame->data[0], *(float*)&frame->data[4]);
            break;

        case MSG_ID_RPDO_2:
            if(GET_NODE_ID(frame->id) != mNodeID) break;
            MC_pdo_profile_velocity(*(float*)&frame->data[0], *(float*)&frame->data[4]);
            break;
            
        case MSG_ID_RPDO_4:
            if(GET_NODE_ID(frame->id) != mNodeID) break;

            MC_pdo_interp_position(*(float*)&frame->data[0]);

            // tx msg
            frame->id = MSG_ID_TPDO_4 + mNodeID;
            frame->dlc = 6;
            *(float*)&frame->data[0] = ACTUAL_POSITION;
            *(uint16_t*)&frame->data[4] = STATUS_WORD;
            send_to_host_or_enqueue(frame);
            break;
        case MSG_ID_RPDO_5:
        {
            if(GET_NODE_ID(frame->id) != mNodeID) break;
            mHeartbeatConsumerTick = get_tick();
            if (frame->dlc != 16) WD_event(6,32);
            g_disconnect_tick = get_tick();  // 断联保护：MIT消息到达时刷新

            float target_pos = *(float*)&frame->data[0];
            float target_vel = *(float*)&frame->data[4];
            float target_cur = *(float*)&frame->data[8];
            if(ODObjs.polarity)
            {
                target_pos = -target_pos;
                target_vel = -target_vel;
                target_cur = -target_cur;
            }
            if (frame->dlc == 16 && (!isfinite(target_pos) || !isfinite(target_vel) || !isfinite(target_cur))) WD_event(6,16);
            wd_writing = 1;
            __DMB();
            MotorControl.pos_set = target_pos;
            MotorControl.velocity_set = target_vel;
            MotorControl.current_mit = target_cur;
            MotorControl.Kp = *(uint16_t*)&frame->data[12]/100.0f;
            MotorControl.Kd = *(uint16_t*)&frame->data[14]/100.0f;
            __DMB();
            wd_writing = 0;
            frame->id = MSG_ID_TPDO_5 + mNodeID;

            int16_t Motor_Temp = MOTOR_TEMPERATURE * 10;
            int16_t Drive_Temp = DRV_TEMPERATURE * 10;
            float feedback_pos = MotorControl.raw_pos;
            float feedback_vel = MotorControl.raw_vel;
            if(ODObjs.polarity)
            {
                feedback_pos = -feedback_pos;
                feedback_vel = -feedback_vel;
            }
            if (g_current_branch == BRANCH_A2_JIEKE_WHEEL) {
                /* Normalize AFTER polarity conversion for both MIT replies. */
                if (feedback_pos < 0.0f) feedback_pos += M_2PI;
                if (feedback_pos >= M_2PI) feedback_pos -= M_2PI;
            }
            *(float*)&frame->data[0] = feedback_pos;
            *(float*)&frame->data[4] = feedback_vel;
            *(float*)&frame->data[8] = ACTUAL_TORQUE; 
            *(int16_t*)&frame->data[12] = Motor_Temp;
            *(int16_t*)&frame->data[14] = Drive_Temp;

            send_mit_feedback(frame);
            break;
		}
           
		case MSG_ID_RPDO_3:
        {
            if(GET_NODE_ID(frame->id) != mNodeID) break;
            mHeartbeatConsumerTick = get_tick();
            if (frame->dlc != 16) WD_event(6,32);
            g_disconnect_tick = get_tick();  // 断联保护：MIT消息到达时刷新

            if( MC_get_state() != MCS_OPERATION)
            {
                uint16_t idx = 0x2003;
                uint8_t data = 3;
                OD_write_1(idx, &data);
                idx = 0x2002;
                uint8_t enable_data[4] = {0x01, 0x00,0x00,0x00};
                OD_write_2(idx, enable_data);
            }
            float target_pos = *(float*)&frame->data[0];
            float target_vel = *(float*)&frame->data[4];
            float target_cur = *(float*)&frame->data[8];
            if(ODObjs.polarity)
            {
                target_pos = -target_pos;
                target_vel = -target_vel;
                target_cur = -target_cur;
            }
            if (frame->dlc == 16 && (!isfinite(target_pos) || !isfinite(target_vel) || !isfinite(target_cur))) WD_event(6,16);
            wd_writing = 1;
            __DMB();
            MotorControl.pos_set = target_pos;
            MotorControl.velocity_set = target_vel;
            MotorControl.current_mit = target_cur;
            MotorControl.Kp = *(uint16_t*)&frame->data[12]/100.0f;
            MotorControl.Kd = *(uint16_t*)&frame->data[14]/100.0f;
            __DMB();
            wd_writing = 0;

            frame->id = MSG_ID_TPDO_5 + mNodeID;
	
            int16_t Motor_Temp = MOTOR_TEMPERATURE * 10;
            int16_t Drive_Temp = DRV_TEMPERATURE * 10;

            float feedback_pos = MotorControl.raw_pos;
            float feedback_vel = MotorControl.raw_vel;
            if(ODObjs.polarity)
            {
                feedback_pos = -feedback_pos;
                feedback_vel = -feedback_vel;
            }
            if (g_current_branch == BRANCH_A2_JIEKE_WHEEL) {
                /* Normalize AFTER polarity conversion for both MIT replies. */
                if (feedback_pos < 0.0f) feedback_pos += M_2PI;
                if (feedback_pos >= M_2PI) feedback_pos -= M_2PI;
            }
            *(float*)&frame->data[0] = feedback_pos;
            *(float*)&frame->data[4] = feedback_vel;
            *(float*)&frame->data[8] = ACTUAL_TORQUE; 
            *(int16_t*)&frame->data[12] = Motor_Temp;
            *(int16_t*)&frame->data[14] = Drive_Temp;

            send_mit_feedback(frame);
            break;		
        }				
        case MSG_ID_DFU:
            if(GET_NODE_ID(frame->id) != mNodeID) break;
        
            // Stop motor
            if(MC_get_state() != MCS_IDLE){
                SOC_pwm_disable();
                MC_set_state(MCS_IDLE);
            }

            if(frame->dlc == 4){
                if(0xDDDDDDDD == *(uint32_t*)&frame->data[0]){
                    if(0 == DFU_start()){
                        // ack
                        *(uint32_t*)&frame->data[0] = 0xDDDDDDDD;
                    }else{
                        // nak
                        *(uint32_t*)&frame->data[0] = 0x00000000;
                    }
                    *(uint32_t*)&frame->data[0] = 0xDDDDDDDD;
                }else
                
                if(0xFFFFFFFF == *(uint32_t*)&frame->data[0]){
                    extern uint32_t calculate_crc32(const uint8_t *data, uint32_t length);
                    extern uint32_t DFU_get_downloaded_size(void);
                    
                    uint32_t downloaded_size = DFU_get_downloaded_size();
                    
                    if (downloaded_size >= 4) {
                        dfu_expected_crc = *(uint32_t *)(APP_BACK_ADDR + downloaded_size - 4);
                        dfu_actual_crc = calculate_crc32((const uint8_t *)APP_BACK_ADDR, downloaded_size - 4);
                    } else {
                        // 防止下载大小异常导致越界
                        dfu_expected_crc = 0xFFFFFFFF;
                        dfu_actual_crc = 0;
                    }
                    
                    if (dfu_actual_crc == dfu_expected_crc && downloaded_size >= 4) {
                        // ack
                        *(uint32_t*)&frame->data[0] = 0xFFFFFFFF;
                        
                        SOC_can_transmit_block(frame);
                        DFU_jump_to_bootloader();
                    } else {
                        // nack
                        *(uint32_t*)&frame->data[0] = 0x00000000;
                    }
                }
                
                send_to_host_or_enqueue(frame);
            }else{
                DFU_data(&frame->data[0]);
        
                // dfu data ack
                frame->dlc = 0;
                send_to_host_or_enqueue(frame);
            }
            break;

        default:
            break;
    }
}

/******************************************************************************/
static bool can_rx(CanFrame *rx_frame)
{
    if((CAN_RFIFO0(CAN0) & CAN_RFIF_RFL_MASK) != 0){
        rx_frame->id = (0x000007FFU & (uint32_t)(GET_RFIFOMI_SFID(CAN_RFIFOMI(CAN0, 0))));
        
        // set CAN DLC
        uint8_t dlc = GET_RFIFOMP_DLENC(CAN_RFIFOMP(CAN0, 0));
        rx_frame->dlc = dlc_to_len_table[dlc];
        
        // set data
        uint8_t i = (dlc_to_len_table[dlc] + 3) >> 2;
        uint32_t *p_temp = (uint32_t*)rx_frame->data;
        for(; i>0U; i--){
            *p_temp = CAN_RFIFOMDATA0(CAN0, 0);
            p_temp ++;
        }
        
        // release FIFO
        CAN_RFIFO0(CAN0) |= CAN_RFIFO0_RFD0;
        
        return true;
    }
    
    return false;
}

void COM_CAN_rx_callback(void)
{
    CanFrame rxframe;
    while (can_rx(&rxframe)) {
        if (fifoBuf_getFree(rx_fifo) < sizeof(CanFrame)) WD_event(6,2);
        fifoBuf_putData(rx_fifo, &rxframe, sizeof(CanFrame));
    }
}
