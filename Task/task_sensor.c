#include <string.h>
#include "FreeRTOS.h"
#include "task.h"

#include "bsp_uart.h"
#include "bsp_delay.h"

#include "driver_ms5837.h"
#include "driver_power.h"
#include "driver_sht30.h"
#include "driver_imu.h"

#include "sys_mode_manager.h"
#include "sys_data_pool.h" 
#include "sys_log.h" 
#include "sys_monitor.h"

#include "task_sensor.h"


#define CABIN_HUMI_LEAK_THRESHOLD  85.0f  // 舱内湿度大于 85% 判定为漏水预警
#define IMU_FUSE_RP_DIFF_THRESHOLD_DEG   (8.0f)   // roll/pitch 差值阈值（单位：度）
#define IMU_FUSE_CONTINUOUS_FAIL_LIMIT    (3u)     // 连续超限次数门限

imu_data_t g_imu_body_frame[IMU_MAX_NUM];

/* ============================================================================
 * 任务句柄实体定义 (分配实际的内存空间)
 * ============================================================================ */
TaskHandle_t IMU_Task_Handler    = NULL;
TaskHandle_t MS5837_Task_Handler = NULL;
TaskHandle_t Power_Task_Handler  = NULL;
TaskHandle_t DHT11_Task_Handler  = NULL;

/* ============================================================================
 * 内部私有任务函数声明 (加 static 防止污染外部命名空间)
 * ============================================================================ */
static void vTask_IMU_Core(void *pvParameters);
static void vTask_MS5837_Core(void *pvParameters);
static void vTask_Power_Core(void *pvParameters);
static void vTask_DHT11_Core(void *pvParameters);

/* ============================================================================
 * 初始化接口：注册并创建所有的传感器任务
 * ============================================================================ */
void Task_Sensor_Init(void)
{
    // 创建 IMU 姿态解析任务
    xTaskCreate((TaskFunction_t ) vTask_IMU_Core,            // 任务核心函数
                (const char * ) "Task_IMU",                  // 任务名称(供调试用)
                (uint16_t       ) IMU_STK_SIZE,              // 任务堆栈大小(字)
                (void * ) NULL,                              // 传递给任务的参数
                (UBaseType_t    ) IMU_TASK_PRIO,             // 任务优先级
                (TaskHandle_t * ) &IMU_Task_Handler);        // 绑定任务句柄

    // 创建 MS5837 深度与水温任务
    xTaskCreate((TaskFunction_t ) vTask_MS5837_Core, 
                (const char * ) "Task_MS5837", 
                (uint16_t       ) MS5837_STK_SIZE, 
                (void * ) NULL, 
                (UBaseType_t    ) MS5837_TASK_PRIO, 
                (TaskHandle_t * ) &MS5837_Task_Handler);

    // 创建 Power 电源监控任务
    xTaskCreate((TaskFunction_t ) vTask_Power_Core, 
                (const char * ) "Task_Power", 
                (uint16_t       ) POWER_STK_SIZE, 
                (void * ) NULL, 
                (UBaseType_t    ) POWER_TASK_PRIO, 
                (TaskHandle_t * ) &Power_Task_Handler);

    // 创建 DHT11 舱内环境监控任务
    xTaskCreate((TaskFunction_t ) vTask_DHT11_Core, 
                (const char * ) "Task_DHT11", 
                (uint16_t       ) DHT11_STK_SIZE, 
                (void * ) NULL, 
                (UBaseType_t    ) DHT11_TASK_PRIO, 
                (TaskHandle_t * ) &DHT11_Task_Handler);
}

static void IMU_Align_To_BodyFrame(imu_data_t *imu)
{
    float temp;

    // --- 加速度映射 ---
    temp = imu->acc[0];
    imu->acc[0] = -imu->acc[1];  // AccX = -AccY_old
    imu->acc[1] = -temp;         // AccY = -AccX_old
    imu->acc[2] = -imu->acc[2];  // AccZ = -AccZ_old

    // --- 角速度映射 ---
    temp = imu->gyro[0];
    imu->gyro[0] = -imu->gyro[1];
    imu->gyro[1] = -temp;
    imu->gyro[2] = -imu->gyro[2];

    // --- 四元数映射 (内部规约: 0=W, 1=X, 2=Y, 3=Z) ---
    temp = imu->quat[0];
    imu->quat[0] =  imu->quat[3]; // W_new = Z_old
    imu->quat[1] =  imu->quat[1]; // X_new = X_old
    imu->quat[2] = -imu->quat[2]; // Y_new = -Y_old
    imu->quat[3] =  temp;         // Z_new = W_old
}

static float prv_abs_float(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static float prv_normalize_angle_error(float error_deg)
{
    /* 把角度误差归一化到 [-180, 180]，避免 179 和 -179 这种环绕误判。 */
    while (error_deg > 180.0f) {
        error_deg -= 360.0f;
    }
    while (error_deg < -180.0f) {
        error_deg += 360.0f;
    }
    return error_deg;
}

static void IMU_Fuse(const imu_data_t frames[], bot_body_state_t *out)
{
    static uint8_t s_imu_mismatch_cnt = 0u;
    const imu_data_t *main_imu;
    const imu_data_t *aux_imu;
    float main_roll = 0.0f;
    float main_pitch = 0.0f;
    float main_yaw = 0.0f;
    float aux_roll = 0.0f;
    float aux_pitch = 0.0f;
    float aux_yaw = 0.0f;
    float roll_diff = 0.0f;
    float pitch_diff = 0.0f;

    if ((frames == NULL) || (out == NULL)) return;

    /*
     * 这里的主输出逻辑保持不变：
     * - IM948 作为主 IMU，提供加速度和角速度；
     * - JY901S 继续提供四元数给控制链路使用。
     * 同时在这里直接比较两路 IMU 的姿态一致性。
     */
    // main_imu = &frames[IMU_JY901S];
    // aux_imu = &frames[IMU_IM948];
    main_imu = &frames[IMU_IM948];
    aux_imu = &frames[IMU_JY901S];

    /* 先把两路四元数都转成欧拉角，再比较 roll 和 pitch。 */
    Driver_IMU_Quaternion_ToEuler_Deg(main_imu->quat, &main_roll, &main_pitch, &main_yaw);
    Driver_IMU_Quaternion_ToEuler_Deg(aux_imu->quat, &aux_roll, &aux_pitch, &aux_yaw);

    /* 对角度差做环绕处理，避免 179 度和 -179 度被误认为差了 358 度。 */
    roll_diff = prv_abs_float(prv_normalize_angle_error(main_roll - aux_roll));
    pitch_diff = prv_abs_float(prv_normalize_angle_error(main_pitch - aux_pitch));

    /* 只看 roll/pitch，一旦连续多次超阈值，就认为 IMU 一致性异常。 */
    if ((roll_diff <= IMU_FUSE_RP_DIFF_THRESHOLD_DEG) &&
        (pitch_diff <= IMU_FUSE_RP_DIFF_THRESHOLD_DEG)) {
        s_imu_mismatch_cnt = 0u;
    } else {
        if (s_imu_mismatch_cnt < 255u) {
            s_imu_mismatch_cnt++;
        }

        if (s_imu_mismatch_cnt >= IMU_FUSE_CONTINUOUS_FAIL_LIMIT) {
            /* 连续异常达到门限后，直接请求系统进入 FAILSAFE。 */
            (void)System_ModeManager_EnterFailsafe(SYS_FAULT_IMU);
        }
    }

    /* 比较通过时，继续输出当前主 IMU 的状态。 */
    out->acc_x = main_imu->acc[0];
    out->acc_y = main_imu->acc[1];
    out->acc_z = main_imu->acc[2];
    out->gyro_x = main_imu->gyro[0];
    out->gyro_y = main_imu->gyro[1];
    out->gyro_z = main_imu->gyro[2];
    memcpy(out->Quater, main_imu->quat, sizeof(float) * 4);
}

/* =========================================================
 * 任务 1：传感器数据获取
 * 加速度、角速度、四元数 50Hz (20ms周期)
 * ========================================================= */

static void vTask_IMU_Core(void *pvParameters)
{
    imu_data_t data_jy901s;
    imu_data_t data_im948;
    bot_body_state_t fused_imu;
    uint8_t log_divider = 0;
    uint32_t jy901s_ore_count = 0;
    uint32_t im948_ore_count = 0;

    // 设定 20ms 的绝对轮询节拍 (50Hz)
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(20); 

    // 3. 实时闭环运行
    while (1)
    {
        // ORE 会让 DMA 永久停止搬运，这里检测到就清掉，让接收自行恢复
        if (bsp_uart_recover_rx_overrun(BSP_UART_IMU2)) {
            jy901s_ore_count++;
        }
        if (bsp_uart_recover_rx_overrun(BSP_UART_IMU1)) {
            im948_ore_count++;
        }

        // --- 轮询 JY901S ---
        uint16_t remain_1 = bsp_uart_get_dma_rx_remaining(BSP_UART_IMU2);
        Driver_IMU_Poll_DMA_Update(IMU_JY901S, remain_1);
        
        if (Driver_IMU_Process(IMU_JY901S, &data_jy901s) == true) 
        {
            // 坐标系转换 (解耦出来的纯逻辑操作)
            IMU_Align_To_BodyFrame(&data_jy901s);
            
            // 存入全局数组
            g_imu_body_frame[IMU_JY901S] = data_jy901s;
        }

        // --- 轮询 IM948 ---
        uint16_t remain_2 = bsp_uart_get_dma_rx_remaining(BSP_UART_IMU1);
        Driver_IMU_Poll_DMA_Update(IMU_IM948, remain_2);
        
        if (Driver_IMU_Process(IMU_IM948, &data_im948) == true) 
        {
            // 坐标系转换
            IMU_Align_To_BodyFrame(&data_im948);
            
            
            // 存入全局数组
            g_imu_body_frame[IMU_IM948] = data_im948;
        }

        IMU_Fuse(g_imu_body_frame, &fused_imu);
        Bot_State_Push_IMU(&fused_imu);
        if(++log_divider >= 50) // 每 50 次循环打印一次日志 (即每 1000ms)
        {
            LOG_INFO("IMU_JY901S Quat[0:%.2f 1:%.2f 2:%.2f 3:%.2f]", 
                      g_imu_body_frame[IMU_JY901S].quat[0], g_imu_body_frame[IMU_JY901S].quat[1], 
                      g_imu_body_frame[IMU_JY901S].quat[2], g_imu_body_frame[IMU_JY901S].quat[3]);
            
            LOG_INFO("IMU_IM948  Quat[0:%.2f 1:%.2f 2:%.2f 3:%.2f]",
                      g_imu_body_frame[IMU_IM948].quat[0], g_imu_body_frame[IMU_IM948].quat[1],
                      g_imu_body_frame[IMU_IM948].quat[2], g_imu_body_frame[IMU_IM948].quat[3]);

            // dma_remain 每秒不变说明根本没有字节进来；ore 持续增加说明数据在进但接收跟不上
            LOG_INFO("IMU rx: JY901S dma_remain=%u ore=%lu | IM948 dma_remain=%u ore=%lu",
                      (unsigned int)remain_1, (unsigned long)jy901s_ore_count,
                      (unsigned int)remain_2, (unsigned long)im948_ore_count);
            log_divider = 0;
        }

        // 严格睡眠 20ms
        Bot_Task_CheckIn_Monitor(TASK_ID_IMU);
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}



/* =========================================================
 * 任务 2：MS5837 深度与水温高频任务
 * 架构优化：深度 50Hz (20ms周期)，温度 2.5Hz (每20次更新一次)
 * ========================================================= */
static void vTask_MS5837_Core(void *pvParameters)
{
    
    uint8_t log_divider = 0;
    
    // 局部缓冲与状态变量
    float cached_temp = 0.0f;
    float press_val = 0.0f;
    float depth_val = 0.0f;
    
    uint8_t depth_state = 0;
    uint8_t temp_state = 0;
    uint8_t temp_count = 0;

    // ---------------------------------------------------------
    // 2. 初始温度强行获取 (系统刚上电，必须等)
    // ---------------------------------------------------------
    Driver_Ms5837_Start_Temp_Conversion();
    vTaskDelay(pdMS_TO_TICKS(10)); 
    Driver_Ms5837_Read_Temp(&cached_temp);

    // 设置基础任务节拍：10ms = 100Hz
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); 

    // ---------------------------------------------------------
    // 3. 进入 100Hz 的状态机大循环
    // ---------------------------------------------------------
    while (1)
    {
        switch (depth_state)
        {
            case 0:
                // 【前半拍】：如果温度转换完成了，趁现在 I2C 空闲赶紧读回来
                if (temp_state == 2)
                {
                    Driver_Ms5837_Read_Temp(&cached_temp);
                    temp_state = 0; 
                }
                
                // 启动深度转换 (随后交出 CPU 10ms)
                Driver_Ms5837_Start_Pressure_Conversion();
                depth_state = 1;
                break;

            case 1:
                // 【后半拍】：经过了 10ms 睡眠，深度 ADC 肯定转换完了，读数据
                Driver_Ms5837_Read_Pressure_Depth(&press_val, &depth_val);
                
                Bot_State_Push_DepthTemp(depth_val, cached_temp);

                if (++log_divider >= 50) {
                    LOG_INFO("MS5837 - Depth: %.2fm, Temp: %.1f C", depth_val, cached_temp);
                    log_divider = 0;
                }

                depth_state = 0; // 重置深度状态
                temp_count++;    // 温度更新倒计时器递增

                // 如果够 20 次了，且总线空闲，启动一次温度转换
                if (temp_count >= 20)
                {
                    if (temp_state == 0) 
                    {
                        Driver_Ms5837_Start_Temp_Conversion();
                        temp_state = 2; // 标记为正在转换，下个 case 0 去读
                        temp_count = 0;
                    }
                }
                break;
        }

        Bot_Task_CheckIn_Monitor(TASK_ID_MS5837);

        // 严格的 10ms 节拍推进
        vTaskDelayUntil(&xLastWakeTime, xFrequency); 
    }
}
/* =========================================================
 * 任务 3：电源电压电流监控任务 (严格周期: 5000ms)
 * ========================================================= */
static void vTask_Power_Core(void *pvParameters)
{
    
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(5000);
    
    float v_val = 0.0f;
    float c_val = 0.0f;

    while (1)
    {
        v_val = Driver_Power_GetVoltage();
        c_val = Driver_Power_GetCurrent();

        Bot_State_Push_Power(v_val, c_val);

        LOG_INFO("Power - Vol: %.5fV, Cur: %.2fA", v_val, c_val);

        Bot_Task_CheckIn_Monitor(TASK_ID_POWER);
        vTaskDelayUntil(&xLastWakeTime, xFrequency); 
    }
}

/* =========================================================
 * 任务 4：舱内温湿度任务 (环境安全监控)
 * T4 底板使用板载 SHT30 (I2C, PB8/PB9)，取代旧版 DHT11。
 * 为不改动任务监控/栈水位上报协议，任务 ID、句柄等仍沿用 DHT11 命名。
 * 升级：加入了基于高湿度的辅助漏水预警判断
 * ========================================================= */
static void vTask_DHT11_Core(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(2000);

    float t_val = 0.0f;
    float h_val = 0.0f;
    bool is_already_leaking = false;
    uint8_t fail_count = 0;
    sht30_status_t st;

    while (1)
    {
        // 1. 发起单次测量，测量期间让出 CPU（不拉伸时钟，未完成时读会 NACK）
        st = Driver_SHT30_StartMeasure();
        if (st == SHT30_OK) {
            vTaskDelay(pdMS_TO_TICKS(SHT30_MEAS_TIME_MS));
            st = Driver_SHT30_ReadMeasure(&t_val, &h_val);
        }

        if (st != SHT30_OK) {
            // 连续失败只每 10 次(约 20s)报一次，避免刷屏
            if ((fail_count++ % 10U) == 0U) {
                LOG_WARNING("Cabin SHT30 read failed: %s", Driver_SHT30_StatusString(st));
            }
        }

        // 2. 读取成功
        if (st == SHT30_OK)
        {
            fail_count = 0;
            //拉取全局快照，看看其他传感器有没有触发过漏水
            Bot_State_LeakStatus_Pull(&is_already_leaking);
            
            //多重漏水融合判定 (核心逻辑！)
            // 如果原本就已经漏水了，或者现在的湿度超过了设定的死亡阈值，就判定为漏水
            bool is_now_leaking = is_already_leaking || (h_val >= CABIN_HUMI_LEAK_THRESHOLD);
            
            //把温湿度和融合后的漏水状态一起安全地推入池中
            Bot_State_Push_CabinEnv(t_val, h_val, is_now_leaking);

            if (is_now_leaking) {
                LOG_WARNING("Cabin SHT30 - LEAK DETECTED! Temp: %.1f C, Humi: %.1f%%", t_val, h_val);
            } else {
                LOG_INFO("Cabin SHT30 - Temp: %.1f C, Humi: %.1f%%, Safe.", t_val, h_val);
            }
        }

        // 3. 睡满 2 秒
        Bot_Task_CheckIn_Monitor(TASK_ID_DHT11);
        vTaskDelayUntil(&xLastWakeTime, xFrequency); 
    }
}
