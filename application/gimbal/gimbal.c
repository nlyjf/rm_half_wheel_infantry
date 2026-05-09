#include "gimbal.h"
#include "robot_def.h"
#include "rs_motor.h"
#include "dmmotor.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "vision.h"
#include "DM_IMU.h"
#include "bsp_dwt.h"
#include "debug_uart6.h" // 寮曞叆 UART6 涓婁綅鏈哄彂閫佹敮鎸?
#include "math.h"        // 閲嶅姏琛ュ伩闇€瑕?cosf
#include "mit_controller.h"
#include <string.h>
#include "FreeRTOS.h" // FreeRTOS 浠诲姟鎺ュ彛
#include "task.h"     // 浠诲姟鏃堕棿鍩哄噯
#include "axis.h"

static float calib_debug_acc_deg_s2;
static float calib_debug_torque_nm;

/********************************************************************** */
/***************************** 澶栭儴鍘熷鏁版嵁 **************************** */
/********************************************************************** */
// 瀹炰緥缁撴瀯浣?
static attitude_t *gimba_IMU_data;        // 浜戝彴IMU鏁版嵁
static DM_IMU_Instance_s *dm_imu;         // DM绯诲垪IMU瀹炰緥锛堝閮↖MU锛?
static RSMotorInstance *yaw_motor;        // yaw杞寸數鏈?
static DMMotorInstance *pitch_down_motor; // 涓媝itch鐢垫満
static DMMotorInstance *pitch_up_motor;   // 涓妏itch鐢垫満
// 鍙戝竷鎺ユ敹鍜屽搴斾俊鎭?
static Publisher_t *gimbal_pub;                   // 浜戝彴搴旂敤娑堟伅鍙戝竷鑰?浜戝彴鍙嶉缁檆md)
static Subscriber_t *gimbal_sub;                  // cmd鎺у埗娑堟伅璁㈤槄鑰?
static Gimbal_Upload_Data_s gimbal_feedback_data; // 鍥炰紶缁檆md鐨勪簯鍙扮姸鎬佷俊鎭?
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 鏉ヨ嚜cmd鐨勬帶鍒朵俊鎭?
// 杞村彉閲忥紵锛燂紵
static Axis_t yaw_axis, pitch_up_axis, pitch_down_axis;
/********************************************************************** */
/******************************* 涓棿鍙橀噺 ****************************** */
/********************************************************************** */
// 璇存槑:
// gimbal_cmd_recv.yaw_ref* 閲囩敤涓栫晫绯粂aw璇箟
// gimbal_cmd_recv.pitch_ref* 閲囩敤鐩稿浜戝彴鍩哄骇鐨刾itch璇箟
// 鍙戠粰瑙嗚鐨勮８ pitch / pitch_vel 涔熺粺涓€涓虹浉瀵逛簯鍙板熀搴х殑pitch璇箟
float pitch_v_base;            // 鐩稿浜戝彴鍩哄骇鐨刾itch瑙掗€熷害娴嬮噺鍊?(掳/s)锛孌M IMU
static float pitch_down_ff_g;  // 鐢ㄤ簬瀛樺偍涓媝itch閲嶅姏琛ュ伩鍓嶉鍊?
static float pitch_up_ff_g;    // 鐢ㄤ簬瀛樺偍涓妏itch閲嶅姏琛ュ伩鍓嶉鍊?
static float roll;             // 褰撳墠鍙戦€佺粰瑙嗚鐨剅oll瑙掑害
static float pitch_x_base;     // 鐩稿浜戝彴鍩哄骇鐨刾itch娴嬮噺鍊?褰撳墠鐢卞弻pitch缂栫爜鍣ㄨ搴﹀弽瑙?
static float yaw_x_ref_dbg;    // yaw鐩爣浣嶇疆璋冭瘯鍙橀噺 (掳)
static float yaw_x_fb_dbg;     // yaw瑙掑害鍙嶉璋冭瘯鍙橀噺 (掳锛屽凡鏍℃鏋佹€?
static float pitch_v_base_lpf; // 鐩稿鍩哄骇pitch瑙掗€熷害涓€闃朵綆閫氭护娉㈠€?(掳/s)
static float pitch_v_ff;       // pitch閫熷害鍓嶉锛屽墠鑰呭搴旂浉瀵逛簯鍙板熀搴itch
static float yaw_v_ff;         // yaw閫熷害鍓嶉锛屽墠鑰呭搴旂浉瀵逛簯鍙板熀搴itch
static float pitch_up_v_ff;    // 涓妏itch閫熷害鍓嶉锛堢敱pitch_ref_dot鎻愪緵锛?
// feedforward computed inside Axis_t now
static uint8_t pitch_v_ref_valid; // 涓妏itch鏄惁浼樺厛鐩存帴浣跨敤 cmd 鏁村舰鍚庣殑 pitch_ref_dot 浣滀负鐩爣閫熷害
static uint8_t yaw_v_ref_valid;   // yaw鏄惁浼樺厛鐩存帴浣跨敤 cmd 鏁村舰鍚庣殑 yaw_ref_dot 浣滀负鐩爣閫熷害
static float pitch_v_ref;         // pitch鍙傝€冮€熷害瑙ｅ寘 (掳/s)锛屾潵鑷猚md鏁村舰鍚庣殑pitch_ref_dot
static float yaw_v_ref;           // yaw鍙傝€冮€熷害瑙ｅ寘 (掳/s)锛屼袱杞存媶鍒嗗垽鏂伩鍏嶆墜鍔╬itch闇囪崱鏃跺悓鏃跺奖鍝峺aw绛栫暐
static float calib_debug_freq_hz; // 鎵褰撳墠棰戠巼 (Hz)锛屼緵璋冭瘯杈撳嚭
/********************************************************************** */
/**************************** 瀹為檯鏁版嵁瀹忓畾涔?*************************** */
/********************************************************************** */
// yaw
#define YAW_TARGET_SPEED_PLANNER_RATIO 1.0f            // yaw閫熷害瑙勫垝鍣ㄨ緭鍑烘瘮渚嬬郴鏁?
#define YAW_MIT_KP 0.0f                                // yaw MIT闃绘姉鎺у埗浣嶇疆澧炵泭 Kp
#define YAW_MIT_KD 0.0f                               // yaw MIT闃绘姉鎺у埗閫熷害澧炵泭 Kd
#define YAW_IDENTIFIED_INERTIA 0.019f                  // yaw杞磋鲸璇嗚浆鍔ㄦ儻閲?(kg路m虏)锛?026-05-09 1-15Hz鎵
#define YAW_FF_SCALE 0.755f                            // yaw鎯€у墠棣堟瘮渚嬶紝0.0~1.0
#define YAW_COULOMB_FF 0.0f                            // yaw搴撲粦鎽╂摝鍓嶉 (Nm)锛岀鍙峰緟浜屾楠岃瘉
#define YAW_VISCOUS_FF 0.014f                          // yaw绮樻€ф懇鎿﹀墠棣?(Nm/(rad/s))
#define YAW_DYNAMIC_FRICTION_FEEDFORWARD 0.0f          // yaw鏃у姩鎽╂摝鍓嶉锛屾敼鐢ㄥ簱浠?绮樻€ф帴鍙?
#define YAW_STATIC_FRICTION_KICK 0.07f                 // yaw闈欐懇鎿︾獊鐮村啿鍑诲姏鐭?(Nm)
#define YAW_STATIC_FRICTION_SPEED_THRESHOLD_DEG_S 2.0f // yaw闈欐懇鎿﹀垽瀹氬疄闄呴€熷害闃堝€?(掳/s)
#define YAW_STATIC_FRICTION_REF_THRESHOLD_DEG_S 8.0f   // yaw闈欐懇鎿﹀垽瀹氬弬鑰冮€熷害闃堝€?(掳/s)
#define YAW_STATIC_FRICTION_KICK_DURATION_S 0.06f      // yaw闈欐懇鎿﹀啿鍑绘寔缁椂闂?(s)
#define YAW_STATIC_FRICTION_STUCK_CONFIRM_S 0.03f      // yaw鍗℃粸纭鏃堕棿 (s)
#define YAW_STATIC_FRICTION_RETRY_COOLDOWN_S 0.12f     // yaw闈欐懇鎿﹂噸璇曞喎鍗存椂闂?(s)
#define YAW_TORQUE_DIR (-1.0f)                         // yaw鐢垫満鍔涚煩鏂瑰悜: 浣縴aw_ref澧炲ぇ瀵瑰簲閫嗘椂閽?
#define YAW_VEL_ALPHA 1.0f                             // YAW杞撮€熷害浣庨€氭护娉㈢郴鏁?
#ifndef YAW_FRICTION_FEEDFORWARD
#define YAW_FRICTION_FEEDFORWARD 0.0f // yaw鎽╂摝鍓嶉榛樿 (Nm)锛屽閮ㄥ彲瑕嗙洊
#endif
// yaw璋冨弬鍙傛暟
#define YAW_CALIBRATE OFF                  // yaw鏍囧畾
#define YAW_MODIFY ON                      // yaw璋冨弬
#define YAW_CALIB_SWEEP_AMP_NM 0.8f        // yaw鎵姝ｅ鸡鍔涚煩骞呭€?(Nm)
#define YAW_CALIB_SWEEP_FREQ_START_HZ 1.5f // yaw鎵璧峰棰戠巼 (Hz)
#define YAW_CALIB_SWEEP_FREQ_END_HZ 1.5f  // yaw鎵缁撴潫棰戠巼 (Hz)
#define YAW_CALIB_SWEEP_DURATION_S 15.0f   // yaw鎵鎬绘椂闀?(s)
#define YAW_CALIB_START_DELAY_S 2.0f       // 浣胯兘鍚庡欢鏃?s)鍐嶅紑濮嬫壂棰戯紝绛変簯鍙扮ǔ瀹?
#define YAW_CALIB_DEBUG_PERIOD_MS 1U        // VOFA璁板綍鍛ㄦ湡锛屽疄闄呭彈浠诲姟鍛ㄦ湡闄愬埗
#define YAW_TUNE_FREQ_HZ 1.5f              // yaw姝ｅ鸡浣嶇疆鎸囦护棰戠巼 (Hz)
#define YAW_TUNE_AMPLITUDE_DEG 30.0f       // yaw姝ｅ鸡浣嶇疆鎸囦护骞呭€?(掳)
// 涓妏itch
#define PITCH_UP_GRAVITY_FF 0.88f // 涓妏itch閲嶅姏琛ュ伩绯绘暟 (Nm)锛屾壂棰戞爣瀹氬€?
#define PITCH_COULOMB_FF 0.040f   // 涓妏itch搴撲粦鎽╂摝鍓嶉 (Nm)锛屾壂棰戝垎鏋愭樉绀?0.01锛岀暀灏忓€艰ˉ鍋?
#define PITCH_VISCOUS_FF 0.020f   // 涓妏itch绮樻€ф懇鎿﹀墠棣?(Nm/(rad/s))
#define PITCH_FF_SCALE 1.00f      // 鎯€у墠棣堟瘮渚嬶紝0.0~1.0
#define PITCH_UP_MIT_KP 0.9f      // 姝ｅ父妯″紡锛堥潪娴嬭瘯锛塸itch MIT浣嶇疆澧炵泭 Kp
#define PITCH_UP_MIT_KD 0.022f    // 姝ｅ父妯″紡锛堥潪娴嬭瘯锛塸itch MIT閫熷害澧炵泭 Kd

#define PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG (gimbal_cmd_recv.pitch_base_relative_zero_offset_deg) // base-relative pitch闆跺亸 (掳)锛屾潵鑷猚md鏍囧畾
// 涓妏itch璋冨弬鍙傛暟
#define PITCH_UP_CALIBRATE OFF                  // 涓妏itch鏍囧畾
#define PITCH_UP_CALIB_STEP 2                   // 鏍囧畾瀛愭楠? 1=閲嶅姏鏍囧畾, 2=鎵杈ㄨ瘑
#define PITCH_UP_CALIB_TORQUE_TEST_NM 0.948f    // 閲嶅姏鏍囧畾鍥哄畾娴嬭瘯鍔涚煩 (Nm)
#define PITCH_UP_CALIB_SWEEP_AMP_NM 0.5f        // 鎵姝ｅ鸡鍔涚煩骞呭€?(Nm)
#define PITCH_UP_CALIB_SWEEP_FREQ_START_HZ 1.0f // 鎵璧峰棰戠巼 (Hz)
#define PITCH_UP_CALIB_SWEEP_FREQ_END_HZ 20.0f  // 鎵缁撴潫棰戠巼 (Hz)
#define PITCH_UP_CALIB_SWEEP_DURATION_S 30.0f   // 鎵鎬绘椂闀?(s)
#define PITCH_UP_CALIB_START_DELAY_S 5.0f       // 浣胯兘鍚庡欢鏃?s)鍐嶅紑濮嬫壂棰戯紝绛変簯鍙扮ǔ瀹?
#define PITCH_UP_MODIFY OFF                     // 涓妏itch璋冨弬: 姝ｅ鸡浣嶇疆璺熻釜+鍓嶉,璋僈d/Kp
#define PITCH_UP_TUNE_FREQ_HZ 1.0f              // 姝ｅ鸡浣嶇疆鎸囦护棰戠巼 (Hz)
#define PITCH_UP_TUNE_AMPLITUDE_DEG 5.0f        // 姝ｅ鸡浣嶇疆鎸囦护骞呭€?(掳)
#define PITCH_UP_MAP_WITH_PITCH_DOWN_REF 0      // 涓妏itch鏄犲皠鏃舵槸鍚︿娇鐢ㄤ笅pitch鍙傝€冧綅缃紙0=浣跨敤瀹炴祴浣嶇疆锛?
// 涓媝itch
#define PITCH_DOWN_SELF_GRAVITY_FF 1.6f               // 涓媝itch鑷韩閲嶅姏鍓嶉鍔涚煩 (Nm)
#define PITCH_DOWN_UPPER_ASSEMBLY_GRAVITY_FF 6.0f     // 涓媝itch鎵胯浇涓婅閰嶄綋鎬婚噸鍔涘墠棣堝姏鐭?(Nm)
#define PITCH_DOWN_REF_MAX_VEL_DEG_S 240.0f           // 涓媝itch鍙傝€冩渶澶ч€熷害 (掳/s)
#define PITCH_DOWN_REF_MAX_ACC_DEG_S2 1200.0f         // 涓媝itch鍙傝€冩渶澶у姞閫熷害 (掳/s虏)
#define PITCH_DOWN_MIT_KP 0.20f                       // 涓媝itch鐨刱p
#define PITCH_DOWN_MIT_KD 0.02f                       // 涓媝itch鐨刱d
#define PITCH_DOWN_FEEDFORWARD_ENABLE 1               // 涓媝itch鍓嶉浣胯兘锛堥噸鍔涜ˉ鍋?閫熷害鑰﹀悎锛?
#define PITCH_DOWN_TORQUE_DIR (1.0f)                  // 涓媝itch鍔涚煩鏂瑰悜绯绘暟锛屽弽鐩告椂鍙?1.0
#define PITCH_DOWN_UPPER_VEL_COUPLING_FF_GAIN 0.8f    // 涓媝itch鎵胯浇涓婅閰嶄綋閫熷害鑰﹀悎鍓嶉澧炵泭
#define PITCH_DOWN_PITCH_UP_TORQUE_COUPLING_GAIN 0.2f // 涓妏itch鍙嶅簲鍔涚煩鍓嶉澧炵泭锛?=鍏抽棴
#define PITCH_DOWN_DEADBAND_DEG 2.0f                  // 閫熷害瑙勫垝姝诲尯 (掳)锛屾鑼冨洿鍐?vel_ref=0
#define PITCH_DOWN_DECEL_START_DEG 15.0f              // 鍑忛€熷紑濮嬭窛绂?(掳)锛岀嚎鎬у噺閫熸璧风偣
#define PITCH_DOWN_UPHOLD_TORQUE_NM 0.4f              // 缁存寔鐩寸珛鐨勫亸缃姏鐭?(Nm)
// 璋冭瘯瀹?
#define ON 1  // 璋冭瘯寮€
#define OFF 0 // 璋冭瘯鍏?

// 杈呭姪鍑芥暟: 杩愬姩瀛﹂€嗚В (IK)
static float map_pitch_ref_to_pitch_up_joint(float pitch_ref_deg, float pitch_down_joint_deg)
{
    // 杩欓噷浣跨敤鐨勬槸 base-relative pitch 鍧愭爣瀹氫箟锛?
    // pitch_x_base = pitch_up_joint - pitch_down_joint - PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG - zero_offset
    // 娉ㄦ剰锛氱數鏈?total_angle 鍦ㄨ噦涓婁话鏃跺噺灏忥紝鍥犳鐩爣搴斿噺鍘?pitch_ref
    return pitch_down_joint_deg + PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG + PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG + pitch_ref_deg;
}

static float calculate_pitch_down_ff_g(float lower_joint_deg, float upper_joint_deg)
{
    float lower_joint_rad = lower_joint_deg * DEGREE_2_RAD;
    float upper_joint_absolute_rad = (lower_joint_deg + upper_joint_deg - 180.0f) * DEGREE_2_RAD;

    float lower_link_gravity = PITCH_DOWN_SELF_GRAVITY_FF * cosf(lower_joint_rad);
    float upper_assembly_gravity = -PITCH_DOWN_UPPER_ASSEMBLY_GRAVITY_FF * cosf(upper_joint_absolute_rad);

    return lower_link_gravity + upper_assembly_gravity;
}

#define YAW_CALIB_MODE_TORQUE_CHIRP 1
#define YAW_CALIB_MODE_VEL_SINE_TORQUE 2
#ifndef YAW_CALIB_MODE
#define YAW_CALIB_MODE YAW_CALIB_MODE_VEL_SINE_TORQUE
#endif
#define YAW_CALIB_VEL_SINE_AMP_DEG_S 90.0f
#define YAW_CALIB_VEL_SINE_FREQ_HZ 1.5f
#define YAW_CALIB_OPEN_TORQUE_LIMIT_NM 1.2f

void GimbalInit()
{
    gimba_IMU_data = INS_Init(); // IMU鍏堝垵濮嬪寲,鑾峰彇濮挎€佹暟鎹寚閽堣祴缁檡aw鐢垫満鐨勫叾浠栨暟鎹潵婧?

    IMU_CAN_Init_Config_s dm_imu_config = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 3,
            .rx_id = 0x13,
        },
    };
    dm_imu = DM_IMU_Init(&dm_imu_config);        // 鍒濆鍖朌M_IMU骞惰幏鍙栧疄渚嬫寚閽?
    IMU_Mode_Set(dm_imu, DM_IMU_DataType_euler); // 璁剧疆IMU宸ヤ綔妯″紡涓烘鎷夎妯″紡
    // YAW,can1,RS05
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1,
            .rx_id = 0xfd,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,                // OTHER_FEED
            .speed_feedback_source = OTHER_FEED,                // OTHER_FEED
            .outer_loop_type = OPEN_LOOP,                       // ANGLE_LOOP
            .close_loop_type = OPEN_LOOP,                       // SPEED_LOOP | ANGLE_LOOP
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL, // 鍙栨秷鍊掔疆锛岄伩鍏嶆鍙嶉鎴栧共鎵?
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,       // MOTOR_DIRECTION_REVERSE 淇敼
            .feedforward_flag = FEEDFORWARD_NONE,               // 绂佺敤搴曞眰鍓嶉锛岄伩鍏嶈В寮曠敤 NULL 瀵艰嚧杈撳嚭涔卞彂鏁?
        },
        .motor_type = RS05,
    };

    // 涓嬮潰鐨凱ITCH,can2,dm4310p
    Motor_Init_Config_s pitch_down_config = {
        .can_init_config = {
            .can_handle = &hcan2, // can2
            .tx_id = 1,
            .rx_id = 0x11,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = OPEN_LOOP,
            .close_loop_type = OPEN_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,       // MOTOR_DIRECTION_NORMAL,//MOTOR_DIRECTION_REVERSE,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL, // FEEDBACK_DIRECTION_NORMAL,//FEEDBACK_DIRECTION_REVERSE,  //FEEDBACK_DIRECTION_REVERSE
            .feedforward_flag = FEEDFORWARD_NONE,
        },
        .motor_type = DM4310,
    };

    // 涓婇潰鐨凱ITCH,can2,dm4310
    Motor_Init_Config_s pitch_up_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 2,
            .rx_id = 0x12,
        },
        .controller_param_init_config = {
            .other_speed_feedback_ptr = &pitch_v_base,              //(&gimba_IMU_data->Gyro[0]),//&gy_re,
            .current_feedforward_ptr = &pitch_up_axis.ff_torque_nm, // 杞存ā鍧楄绠楃殑鎬诲墠棣?
            .speed_feedforward_ptr = &pitch_up_v_ff,                // 瑙嗚鍙戦€佺殑閫熷害鍓嶉
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = OPEN_LOOP,
            .close_loop_type = OPEN_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,       // MOTOR_DIRECTION_NORMAL,//MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL, // FEEDBACK_DIRECTION_NORMAL,//FEEDBACK_DIRECTION_REVERSE,  //FEEDBACK_DIRECTION_REVERSE
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,
        },
        .motor_type = DM4310,
    };

    // 鐢垫満瀵箃otal_angle闂幆,涓婄數鏃朵负闆?浼氫繚鎸侀潤姝?鏀跺埌閬ユ帶鍣ㄦ暟鎹啀鍔?
    yaw_motor = RSMotorInit(&yaw_config);
    pitch_down_motor = DMMotorInit(&pitch_down_config);
    pitch_up_motor = DMMotorInit(&pitch_up_config);

#if YAW_CALIBRATE == ON || YAW_MODIFY == ON || PITCH_UP_CALIBRATE == ON || PITCH_UP_MODIFY == ON
    DebugUart6_Init(5, YAW_CALIB_DEBUG_PERIOD_MS, 0);
#else
    DebugUart6_Init(12, 2, 0);
#endif

    // pitch_down_motor->pos_limit_enable = 1;
    pitch_down_motor->pos_limit_min = 0.0f;  // 涓嬮檺,鍗曚綅搴?   鏈烘闄愪綅0搴?
    pitch_down_motor->pos_limit_max = 75.0f; // 涓婇檺,鍗曚綅搴?  鏈烘闄愪綅80搴?
    // 鎸夌敤鎴疯姹傦細鍙栨秷涓妏itch鍏宠妭鐨勬湰鍦扮洰鏍囪闄愪綅锛屼繚鐣欎笅pitch鏈烘淇濇姢銆?
    // pitch_up_motor->pos_limit_enable = 1;
    // pitch_up_motor->pos_limit_min = -10.0f;
    // pitch_up_motor->pos_limit_max = 90.0f;

    // vision_to_init();
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));

    // === 鍒濆鍖栬酱妯″潡 ===
    {
        // Yaw杞? IMU鍙嶉, 鍔ㄦ懇鎿?闈欐懇鎿︾獊鐮? 鐜粫浣胯兘
        AxisPhysics_t yaw_phys = {
            .inertia_kgm2 = YAW_IDENTIFIED_INERTIA,
            .ff_scale = YAW_FF_SCALE,
            .coulomb_nm = YAW_COULOMB_FF,
            .viscous_nm_per_rad_s = YAW_VISCOUS_FF,
            .dynamic_friction_nm = YAW_DYNAMIC_FRICTION_FEEDFORWARD,
            .static_kick_nm = YAW_STATIC_FRICTION_KICK,
            .static_speed_thresh_deg_s = YAW_STATIC_FRICTION_SPEED_THRESHOLD_DEG_S,
            .static_ref_thresh_deg_s = YAW_STATIC_FRICTION_REF_THRESHOLD_DEG_S,
            .static_kick_duration_s = YAW_STATIC_FRICTION_KICK_DURATION_S,
            .static_stuck_confirm_s = YAW_STATIC_FRICTION_STUCK_CONFIRM_S,
            .static_kick_cooldown_s = YAW_STATIC_FRICTION_RETRY_COOLDOWN_S,
        };
        AxisControl_t yaw_ctrl = {
            .mit_kp = YAW_MIT_KP,
            .mit_kd = YAW_MIT_KD,
            .max_vel_deg_s = YAW_REF_MAX_VEL_DEG_S,
            .max_acc_deg_s2 = YAW_REF_MAX_ACC_DEG_S2,
            .wrap_enable = 1,
            .speed_planner_ratio = YAW_TARGET_SPEED_PLANNER_RATIO,
        };
        Axis_Init(&yaw_axis, &yaw_phys, &yaw_ctrl, NULL);

        // Pitch Up杞? 缂栫爜鍣ㄥ弽棣? 閲嶅姏+搴撲粦+绮樻€ф懇鎿? 鎯€у墠棣?
        AxisPhysics_t pu_phys = {
            .gravity_nm = PITCH_UP_GRAVITY_FF,
            .inertia_kgm2 = PITCH_INERTIA,
            .ff_scale = PITCH_FF_SCALE,
            .coulomb_nm = PITCH_COULOMB_FF,
            .viscous_nm_per_rad_s = PITCH_VISCOUS_FF,
        };
        AxisControl_t pu_ctrl = {
            .mit_kp = PITCH_UP_MIT_KP,
            .mit_kd = PITCH_UP_MIT_KD,
            .max_vel_deg_s = PITCH_REF_MAX_VEL_DEG_S,
            .max_acc_deg_s2 = PITCH_REF_MAX_ACC_DEG_S2,
            .wrap_enable = 0,
            .speed_planner_ratio = 1.0f,
        };
        Axis_Init(&pitch_up_axis, &pu_phys, &pu_ctrl, NULL);

        // Pitch Down杞? 缂栫爜鍣ㄥ弽棣? 鏃犳懇鎿?鎯€у墠棣? 浣嶇疆闄愬箙
        AxisPhysics_t pd_phys = {0};
        AxisControl_t pd_ctrl = {
            .mit_kp = PITCH_DOWN_MIT_KP,
            .mit_kd = PITCH_DOWN_MIT_KD,
            .max_vel_deg_s = PITCH_DOWN_REF_MAX_VEL_DEG_S,
            .max_acc_deg_s2 = PITCH_DOWN_REF_MAX_ACC_DEG_S2,
            .wrap_enable = 0,
            .speed_planner_ratio = 1.0f,
        };
        AxisLimit_t pd_lim = {
            .enable = 1,
            .min_deg = 0.0f,
            .max_deg = 75.0f,
        };
        Axis_Init(&pitch_down_axis, &pd_phys, &pd_ctrl, &pd_lim);
    }
}

/* 鏈哄櫒浜轰簯鍙版帶鍒舵牳蹇冧换鍔?鍚庣画鑰冭檻鍙繚鐣橧MU鎺у埗,涓嶅啀闇€瑕佺數鏈虹殑鍙嶉 */
// 浠ｇ爜椤哄簭鏀逛负锛氳幏鍙栧師濮嬫暟鎹?鈫?鍏卞悓鏁版嵁璁＄畻(鍚鏁? 鈫?澶嶄綅澶勭悊 鈫?妯″紡鍒囨崲 鈫?yaw璁＄畻/娴嬭瘯璁＄畻 鈫?pitch_up璁＄畻/娴嬭瘯璁＄畻 鈫?pitch_down璁＄畻/娴嬭瘯璁＄畻 鈫掕緭鍑?
void GimbalTask()
{
    /********************************************************************** */
    /*************************** 鑾峰彇鍘熷鏁版嵁 ****************************** */
    /********************************************************************** */
    static uint8_t last_reset_seq = 0;
    float now_s = DWT_GetTimeline_ms() * 0.001f;
    // 鑾峰彇浜戝彴鎺у埗鏁版嵁
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    /********************************************************************** */
    /************************ 鍏卞悓鏁版嵁璁＄畻(鍚鏁? ************************* */
    /********************************************************************** */
    pitch_x_base = pitch_up_motor->measure.total_angle - pitch_down_motor->measure.position - PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG - PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG;
    while (pitch_x_base > 180.0f)
    {
        pitch_x_base -= 360.0f;
    }
    while (pitch_x_base < -180.0f)
    {
        pitch_x_base += 360.0f;
    }

    pitch_v_base = -(dm_imu->IMU_Driver_Data.gyro[1]) * RAD_2_DEGREE;
    pitch_v_base_lpf = 0.3f * pitch_v_base + 0.7f * pitch_v_base_lpf;
    pitch_up_ff_g = PITCH_UP_GRAVITY_FF * cosf(pitch_x_base * DEGREE_2_RAD);

    roll = dm_imu->IMU_Driver_Data.roll;

    pitch_down_ff_g = calculate_pitch_down_ff_g(
        pitch_down_motor->measure.position,
        pitch_up_motor->measure.total_angle);

    pitch_v_ref = gimbal_cmd_recv.pitch_ref_dot * RAD_2_DEGREE;
    yaw_v_ref = gimbal_cmd_recv.yaw_ref_dot * RAD_2_DEGREE;
    float pitch_ref_ddot_deg_s2 = gimbal_cmd_recv.pitch_ref_ddot * RAD_2_DEGREE;
    float yaw_ref_ddot_deg_s2 = gimbal_cmd_recv.yaw_ref_ddot * RAD_2_DEGREE;
    if (!isfinite(pitch_ref_ddot_deg_s2))
    {
        pitch_ref_ddot_deg_s2 = 0.0f;
    }
    else if (pitch_ref_ddot_deg_s2 > PITCH_REF_MAX_ACC_DEG_S2)
    {
        pitch_ref_ddot_deg_s2 = PITCH_REF_MAX_ACC_DEG_S2;
    }
    else if (pitch_ref_ddot_deg_s2 < -PITCH_REF_MAX_ACC_DEG_S2)
    {
        pitch_ref_ddot_deg_s2 = -PITCH_REF_MAX_ACC_DEG_S2;
    }
    if (!isfinite(yaw_ref_ddot_deg_s2))
    {
        yaw_ref_ddot_deg_s2 = 0.0f;
    }
    else if (yaw_ref_ddot_deg_s2 > YAW_REF_MAX_ACC_DEG_S2)
    {
        yaw_ref_ddot_deg_s2 = YAW_REF_MAX_ACC_DEG_S2;
    }
    else if (yaw_ref_ddot_deg_s2 < -YAW_REF_MAX_ACC_DEG_S2)
    {
        yaw_ref_ddot_deg_s2 = -YAW_REF_MAX_ACC_DEG_S2;
    }
    pitch_v_ref_valid = isfinite(pitch_v_ref);
    yaw_v_ref_valid = isfinite(yaw_v_ref);

    float pitch_ref_speed_valid = pitch_v_ref_valid && fabsf(pitch_v_ref) > 0.01f;
    float yaw_ref_speed_valid = yaw_v_ref_valid && fabsf(yaw_v_ref) > 0.01f;

    pitch_v_ff = -gimba_IMU_data->Gyro[1] * RAD_2_DEGREE;
    yaw_v_ff = (gimba_IMU_data->Gyro[2] * RAD_2_DEGREE) + (yaw_ref_speed_valid ? yaw_v_ref : 0.0f);
    pitch_up_v_ff = pitch_ref_speed_valid ? pitch_v_ref : 0.0f;

    /********************************************************************** */
    /***************************** 澶嶄綅澶勭悊 ******************************** */
    /********************************************************************** */
    if (gimbal_cmd_recv.reset_seq != last_reset_seq) // 浜戝彴鐢垫満澶嶄綅
    {
        // 娓呴櫎鐢垫満閿欒淇濇姢(灏ゅ叾鏄伒瓒崇數鏈鸿€佹槸鍫佃浆淇濇姢)
        RSMotorSetMode(RS_CMD_CLEAR_ERROR, yaw_motor);
        DMMotorSetMode(DM_CMD_RESET_MODE, pitch_down_motor);
        DWT_Delay(0.1);
        DMMotorSetMode(DM_CMD_RESET_MODE, pitch_up_motor);
        DWT_Delay(0.1);
        RSMotorSetMode(RS_CMD_RESET_MODE, yaw_motor);
        DWT_Delay(0.1);
        DMMotorSetMode(DM_CMD_MOTOR_MODE, pitch_down_motor);
        DWT_Delay(0.1);
        DMMotorSetMode(DM_CMD_MOTOR_MODE, pitch_up_motor);
        DWT_Delay(0.1);
        RSMotorSetMode(RS_CMD_MOTOR_MODE, yaw_motor);
        DWT_Delay(0.1);
        last_reset_seq = gimbal_cmd_recv.reset_seq;
    }

    if (yaw_motor->daemon->temp_count == 0 && pitch_down_motor->motor_daemon->temp_count == 0 && pitch_up_motor->motor_daemon->temp_count == 0)
    {
        gimbal_feedback_data.gimbal_state = GIMBAL_DEAD;
    }
    else
    {
        gimbal_feedback_data.gimbal_state = GIMBAL_ALIVE;
    }

    /********************************************************************** */
    /***************************** 妯″紡鍒囨崲 ******************************** */
    /********************************************************************** */
    float pitch_up_joint_target_deg = pitch_up_motor->measure.total_angle;
    uint8_t pitch_up_enable_mit = 0;
    float pitch_down_joint_target_deg = pitch_down_motor->measure.position;
    uint8_t pitch_down_enable_mit = 0;
    float yaw_world_target_deg = yaw_motor->motor_controller.angle_PID.Measure;
    uint8_t yaw_enable_mit = 0;

    yaw_x_ref_dbg = 0.0f;
    yaw_x_fb_dbg = gimba_IMU_data->YawTotalAngle;
    uint8_t pitch_control_enabled = gimbal_cmd_recv.pitch_control_enabled;

    switch (gimbal_cmd_recv.gimbal_mode)
    {
    case GIMBAL_ZERO_FORCE:
        RSMotorStop(yaw_motor);
        DMMotorStop(pitch_down_motor);
        DMMotorStop(pitch_up_motor);
        yaw_enable_mit = 0;
        pitch_down_enable_mit = 0;
        pitch_up_enable_mit = 0;
        break;
    case GIMBAL_GYRO_MODE:
        RSMotorEnable(yaw_motor);
        yaw_world_target_deg = gimbal_cmd_recv.yaw_ref;
        yaw_enable_mit = 1;

        if (pitch_control_enabled)
        {
            pitch_down_joint_target_deg = gimbal_cmd_recv.pitch_down_ref;
            pitch_down_enable_mit = 1;

            DMMotorEnable(pitch_down_motor);
            DMMotorEnable(pitch_up_motor);

            if (gimbal_cmd_recv.hole_passing_mode == HOLE_PASSING_ON)
            {
                pitch_up_joint_target_deg = map_pitch_ref_to_pitch_up_joint(
                    gimbal_cmd_recv.pitch_ref,
                    PITCH_UP_MAP_WITH_PITCH_DOWN_REF ? pitch_down_joint_target_deg : pitch_down_motor->measure.position);
                pitch_up_enable_mit = 1;
            }
            else
            {
                pitch_up_joint_target_deg = map_pitch_ref_to_pitch_up_joint(
                    gimbal_cmd_recv.pitch_ref,
                    PITCH_UP_MAP_WITH_PITCH_DOWN_REF ? pitch_down_joint_target_deg : pitch_down_motor->measure.position);
                pitch_up_enable_mit = 1;
            }
        }
        else
        {
            DMMotorStop(pitch_down_motor);
            DMMotorStop(pitch_up_motor);
            pitch_down_enable_mit = 0;
            pitch_up_enable_mit = 0;
        }
        break;
    case GIMBAL_FREE_MODE:
        RSMotorEnable(yaw_motor);
        yaw_world_target_deg = gimbal_cmd_recv.yaw_ref;
        yaw_enable_mit = 1;

        if (pitch_control_enabled)
        {
            DMMotorEnable(pitch_down_motor);
            DMMotorEnable(pitch_up_motor);

            pitch_down_joint_target_deg = gimbal_cmd_recv.pitch_down_ref;
            pitch_down_enable_mit = 1;

            pitch_up_joint_target_deg = map_pitch_ref_to_pitch_up_joint(
                gimbal_cmd_recv.pitch_ref,
                PITCH_UP_MAP_WITH_PITCH_DOWN_REF ? pitch_down_joint_target_deg : pitch_down_motor->measure.position);
            pitch_up_enable_mit = 1;
        }
        else
        {
            DMMotorStop(pitch_down_motor);
            DMMotorStop(pitch_up_motor);
            pitch_down_enable_mit = 0;
            pitch_up_enable_mit = 0;
        }
        break;
    default:
        yaw_enable_mit = 0;
        pitch_down_enable_mit = 0;
        pitch_up_enable_mit = 0;
        break;
    }

    /********************************************************************** */
    /****************************** yaw璁＄畻 ******************************** */
    /********************************************************************** */

    // float upper_pitch_dynamic_coupling = PITCH_DOWN_UPPER_VEL_COUPLING_FF_GAIN * pitch_v_base_lpf; // 涓妏itch鑰﹀悎鍔涚煩锛屽綋鍓嶄繚鎸佷负0

    if (yaw_enable_mit)
    {
#if YAW_CALIBRATE == ON
#if YAW_CALIB_MODE == YAW_CALIB_MODE_VEL_SINE_TORQUE
        static float yaw_vel_sine_start_s = 0.0f;
        static float yaw_vel_sine_pos_start_deg = 0.0f;
        if (yaw_vel_sine_start_s == 0.0f)
        {
            yaw_vel_sine_start_s = now_s;
            yaw_vel_sine_pos_start_deg = gimba_IMU_data->YawTotalAngle;
        }

        float t_local = now_s - yaw_vel_sine_start_s;
        float pos_ref_deg = yaw_vel_sine_pos_start_deg;
        float vel_ref_deg_s = 0.0f;
        float acc_ref_deg_s2 = 0.0f;
        float inst_freq_hz = 0.0f;

        if (t_local >= YAW_CALIB_START_DELAY_S)
        {
            float t_test = t_local - YAW_CALIB_START_DELAY_S;
            float omega = 2.0f * 3.14159265f * YAW_CALIB_VEL_SINE_FREQ_HZ;
            float phase = omega * t_test;
            inst_freq_hz = YAW_CALIB_VEL_SINE_FREQ_HZ;
            pos_ref_deg = yaw_vel_sine_pos_start_deg
                          + (YAW_CALIB_VEL_SINE_AMP_DEG_S / omega) * (1.0f - cosf(phase));
            vel_ref_deg_s = YAW_CALIB_VEL_SINE_AMP_DEG_S * sinf(phase);
            acc_ref_deg_s2 = YAW_CALIB_VEL_SINE_AMP_DEG_S * omega * cosf(phase);
        }
        calib_debug_freq_hz = inst_freq_hz;

        yaw_axis.pos_fb_deg = gimba_IMU_data->YawTotalAngle;
        yaw_axis.vel_fb_deg_s = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;
        yaw_axis.extra_ff_nm = 0.0f;
        yaw_axis.control.mit_kp = YAW_MIT_KP;
        yaw_axis.control.mit_kd = YAW_MIT_KD;
        Axis_SetReference(&yaw_axis, pos_ref_deg, vel_ref_deg_s, acc_ref_deg_s2);
        Axis_Update(&yaw_axis, now_s);
        if (yaw_axis.total_torque_nm > YAW_CALIB_OPEN_TORQUE_LIMIT_NM)
            yaw_axis.total_torque_nm = YAW_CALIB_OPEN_TORQUE_LIMIT_NM;
        else if (yaw_axis.total_torque_nm < -YAW_CALIB_OPEN_TORQUE_LIMIT_NM)
            yaw_axis.total_torque_nm = -YAW_CALIB_OPEN_TORQUE_LIMIT_NM;

        yaw_x_ref_dbg = vel_ref_deg_s;
        yaw_x_fb_dbg = yaw_axis.vel_fb_deg_s;
        calib_debug_acc_deg_s2 = acc_ref_deg_s2;
        calib_debug_torque_nm = yaw_axis.total_torque_nm;
#else
        // === 鎵杈ㄨ瘑 - chirp 鍔涚煩 ===
        // 鏂藉姞绾彉棰戞寮﹀姏鐭╋紝鍏抽棴鎵€鏈夊墠棣堝拰闃绘姉鎺у埗
        static float yaw_calib_sweep_start_s = 0.0f;
        static float yaw_calib_sweep_phase = 0.0f;
        static float yaw_calib_sweep_last_now = 0.0f;

        if (yaw_calib_sweep_start_s == 0.0f)
        {
            yaw_calib_sweep_start_s = now_s;
            yaw_calib_sweep_phase = 0.0f;
            yaw_calib_sweep_last_now = now_s;
        }

        float t_local = now_s - yaw_calib_sweep_start_s;
        float sweep_torque = 0.0f;
        float inst_freq_hz = 0.0f;

        // 寤惰繜鏈熼棿淇濇寔闈欐锛堥浂鍔涚煩锛?
        if (t_local < YAW_CALIB_START_DELAY_S)
        {
            sweep_torque = 0.0f;
            inst_freq_hz = 0.0f;
        }
        else
        {
            float t_sweep = t_local - YAW_CALIB_START_DELAY_S;
            if (t_sweep > YAW_CALIB_SWEEP_DURATION_S)
                t_sweep = YAW_CALIB_SWEEP_DURATION_S;

            inst_freq_hz = YAW_CALIB_SWEEP_FREQ_START_HZ + (YAW_CALIB_SWEEP_FREQ_END_HZ - YAW_CALIB_SWEEP_FREQ_START_HZ) * (t_sweep / YAW_CALIB_SWEEP_DURATION_S);

            float dt = now_s - yaw_calib_sweep_last_now;
            if (dt > 0.001f)
            {
                yaw_calib_sweep_phase += 2.0f * 3.14159265f * inst_freq_hz * dt;
                yaw_calib_sweep_last_now = now_s;
            }

            sweep_torque = YAW_CALIB_SWEEP_AMP_NM * sinf(yaw_calib_sweep_phase);
        }
        calib_debug_freq_hz = inst_freq_hz;

        // 鐩存帴璁剧疆杈撳嚭锛岀粫杩嘇xis_Update鐨勬墍鏈夊墠棣堣绠?
        yaw_axis.pos_fb_deg = gimba_IMU_data->YawTotalAngle;
        yaw_axis.vel_fb_deg_s = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;
        yaw_axis.extra_ff_nm = 0.0f;
        yaw_axis.friction_ff_nm = 0.0f;
        yaw_axis.inertia_ff_nm = 0.0f;
        yaw_axis.ff_torque_nm = 0.0f;
        yaw_axis.impedance_torque_nm = 0.0f;
        yaw_axis.total_torque_nm = sweep_torque; // 绾痗hirp鍔涚煩

        yaw_x_ref_dbg = yaw_axis.pos_fb_deg;
        yaw_x_fb_dbg = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;
        calib_debug_acc_deg_s2 = 0.0f;
        calib_debug_torque_nm = yaw_axis.total_torque_nm;

#endif
#elif YAW_MODIFY == ON /* yaw calc */
        // === 浣嶇疆璺熻釜璋冨弬 - 姝ｅ鸡浣嶇疆鎸囦护 ===
        static float yaw_tune_start_s = 0.0f;
        static float yaw_vel_lpf = 0.0f; // 閫熷害浣庨€氭护娉?
        if (yaw_tune_start_s == 0.0f)
        {
            yaw_tune_start_s = now_s;
            yaw_vel_lpf = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;
        }

        float tune_t = now_s - yaw_tune_start_s;
        float omega = 2.0f * 3.14159265f * YAW_TUNE_FREQ_HZ;
        float tune_pos_ref = YAW_TUNE_AMPLITUDE_DEG * sinf(omega * tune_t);
        float tune_vel_ref = YAW_TUNE_AMPLITUDE_DEG * omega * cosf(omega * tune_t);
        float tune_acc_ref = -YAW_TUNE_AMPLITUDE_DEG * omega * omega * sinf(omega * tune_t);

        // 閫熷害浣庨€氭护娉?(alpha=0.2, fc~60Hz)
        float yaw_vel_raw = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;
        yaw_vel_lpf = YAW_VEL_ALPHA * yaw_vel_raw + (1.0f - YAW_VEL_ALPHA) * yaw_vel_lpf;

        yaw_axis.pos_fb_deg = gimba_IMU_data->YawTotalAngle;
        yaw_axis.vel_fb_deg_s = yaw_vel_lpf;
        yaw_axis.extra_ff_nm = 0.0f;
        yaw_axis.control.mit_kp = YAW_MIT_KP;
        yaw_axis.control.mit_kd = YAW_MIT_KD;
        Axis_SetReference(&yaw_axis, tune_pos_ref, tune_vel_ref, tune_acc_ref);
        Axis_Update(&yaw_axis, now_s);
        yaw_x_ref_dbg = tune_vel_ref;
        yaw_x_fb_dbg = yaw_axis.vel_fb_deg_s;
        calib_debug_acc_deg_s2 = tune_acc_ref;
        calib_debug_torque_nm = yaw_axis.total_torque_nm;


#else // 姝ｅ父鎺у埗
        yaw_axis.pos_fb_deg = gimba_IMU_data->YawTotalAngle;
        yaw_axis.vel_fb_deg_s = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;
        yaw_world_target_deg = gimbal_cmd_recv.yaw_ref;

        uint8_t yaw_direct_derivative_mode =
            ((gimbal_cmd_recv.manual_direct_ref_derivatives && yaw_v_ref_valid) ? 1u : 0u);
        float vel_ref = yaw_direct_derivative_mode ? yaw_v_ref
                                                   : (yaw_ref_speed_valid ? yaw_v_ref : NAN);

        Axis_SetReference(&yaw_axis, yaw_world_target_deg,
                          vel_ref, yaw_ref_ddot_deg_s2);

        // 鍔ㄦ懇鎿﹀墠棣堬紙浠呭湪姝ｅ父鎺у埗妯″紡涓嬪惎鐢級
        float yaw_extra_friction = 0.0f;
        if (!yaw_ref_speed_valid && fabsf(yaw_v_ff) > 0.01f)
        {
            yaw_extra_friction = (yaw_v_ff > 0.0f) ? YAW_DYNAMIC_FRICTION_FEEDFORWARD : -YAW_DYNAMIC_FRICTION_FEEDFORWARD;
        }
        yaw_axis.extra_ff_nm = yaw_extra_friction;

        yaw_axis.control.mit_kp = YAW_MIT_KP;
        yaw_axis.control.mit_kd = YAW_MIT_KD;
        Axis_Update(&yaw_axis, now_s);

        yaw_x_ref_dbg = yaw_world_target_deg;
        yaw_x_fb_dbg = yaw_axis.pos_fb_deg;
#endif
        // === 鏋佹€ч獙璇佹祴璇曪細瑕嗙洊鎵€鏈夊奖鍝岰AN鍙戦€佺殑閲忥紝鏂藉姞鍥哄畾鍔涚煩 ===
        // 鍏抽棴闃绘姉鎺у埗锛屾竻闆跺墠棣堬紝浠呮柦鍔犳祴璇曞姏鐭?
        // yaw_axis.impedance_torque_nm = 0.0f; // 娓呴浂闃绘姉鍔涚煩
        // yaw_axis.ff_torque_nm = 0.0f;        // 娓呴浂鍓嶉鍔涚煩
        // yaw_axis.total_torque_nm = 0.1f;     // 鏂藉姞0.1Nm姝ｅ姏鐭╂祴璇?
        // 纭畾浜嗭紝鍙戦€?0.1nm锛屼簯鍙伴€嗘椂閽堣浆鍔?
        // 鎵嬪姩閫嗘椂閽堣浆鍔ㄤ簯鍙板彂鐢熷涓嬪彉鍖栵細
        // 1. yaw_motor.measure.position鍑忓皬锛?-360锛?
        // 2. yaw_motor.measure.total_angle濮嬬粓涓?
        // 3. gimba_IMU_data.YawTotalAngle澧炲ぇ锛堟棤鑼冨洿锛?
    }

    /********************************************************************** */
    /******************** pitch_up璁＄畻/娴嬭瘯璁＄畻 **************************** */
    /********************************************************************** */

    if (pitch_up_enable_mit)
    {
#if PITCH_UP_CALIBRATE == ON
#if PITCH_UP_CALIB_STEP == 1
        // === Step 1: 閲嶅姏鏍囧畾 - 鍥哄畾灏忓姏鐭?===
        // 鍏抽棴閲嶅姏鍓嶉锛屾柦鍔犲浐瀹氭祴璇曞姏鐭┿€傝嫢 PITCH_UP_GRAVITY_FF * cos(pitch_x_base) 姝ｇ‘鎶垫秷閲嶅姏锛?
        // 鍒欎簯鍙伴潤姝紙鎴栨瀬缂撴參婕傜Щ锛夛紱鍚﹀垯鍖€閫熻浆鍔ㄣ€傜敤鎴锋嵁姝よ皟鏁村畯銆?
        pitch_up_axis.pos_fb_deg = pitch_up_motor->measure.total_angle;
        pitch_up_axis.vel_fb_deg_s = pitch_v_base_lpf;
        pitch_up_axis.control.mit_kp = 0.0f;
        pitch_up_axis.control.mit_kd = 0.0f; // 寰急闃诲凹
        Axis_SetReference(&pitch_up_axis, pitch_up_axis.pos_fb_deg, NAN, 0.0f);
        pitch_up_axis.extra_ff_nm = (float)PITCH_UP_CALIB_TORQUE_TEST_NM;
        Axis_Update(&pitch_up_axis, now_s);
#elif PITCH_UP_CALIB_STEP == 2
        // === Step 2: 鎵杈ㄨ瘑 - chirp 鍔涚煩 ===
        // 閲嶅姏鍓嶉淇濇寔锛屽彔鍔犲彉棰戞寮﹀姏鐭┿€侾C绔褰曞搷搴斿仛棰戝搷鍒嗘瀽锛岃鲸璇嗘儻閲?鎽╂摝銆?
        static float calib_sweep_start_s = 0.0f;
        static float calib_sweep_phase = 0.0f;
        static float calib_sweep_last_now = 0.0f;

        if (calib_sweep_start_s == 0.0f)
        {
            calib_sweep_start_s = now_s;
            calib_sweep_phase = 0.0f;
            calib_sweep_last_now = now_s;
        }

        float t_local = now_s - calib_sweep_start_s;
        float sweep_torque = 0.0f;
        float inst_freq_hz = 0.0f;

        if (t_local >= PITCH_UP_CALIB_START_DELAY_S)
        {
            float t_sweep = t_local - PITCH_UP_CALIB_START_DELAY_S;
            if (t_sweep > PITCH_UP_CALIB_SWEEP_DURATION_S)
                t_sweep = PITCH_UP_CALIB_SWEEP_DURATION_S;

            inst_freq_hz = PITCH_UP_CALIB_SWEEP_FREQ_START_HZ + (PITCH_UP_CALIB_SWEEP_FREQ_END_HZ - PITCH_UP_CALIB_SWEEP_FREQ_START_HZ) * (t_sweep / PITCH_UP_CALIB_SWEEP_DURATION_S);

            float dt = now_s - calib_sweep_last_now;
            if (dt > 0.001f)
            {
                calib_sweep_phase += 2.0f * 3.14159265f * inst_freq_hz * dt;
                calib_sweep_last_now = now_s;
            }

            sweep_torque = PITCH_UP_CALIB_SWEEP_AMP_NM * sinf(calib_sweep_phase);
        }
        calib_debug_freq_hz = inst_freq_hz;

        pitch_up_axis.pos_fb_deg = pitch_up_motor->measure.total_angle;
        pitch_up_axis.vel_fb_deg_s = pitch_v_base_lpf;
        pitch_up_axis.control.mit_kp = 0.0f;
        pitch_up_axis.control.mit_kd = 0.0f;
        Axis_SetReference(&pitch_up_axis, pitch_up_axis.pos_fb_deg, NAN, 0.0f);
        pitch_up_axis.extra_ff_nm = pitch_up_ff_g + sweep_torque;
        Axis_Update(&pitch_up_axis, now_s);
#endif
#elif PITCH_UP_MODIFY == ON
        // === Step 3: 浣嶇疆璺熻釜璋冨弬 - 姝ｅ鸡浣嶇疆鎸囦护 ===
        // 鐢熸垚姝ｅ鸡浣嶇疆鍙傝€冿紝姹傚寰楅€熷害/鍔犻€熷害鍓嶉銆傚厛璋?Kd锛堥樆灏硷級锛屽啀璋?Kp锛堝垰搴︼級銆?
        static float tune_start_s = 0.0f;
        if (tune_start_s == 0.0f)
            tune_start_s = now_s;

        float tune_t = now_s - tune_start_s;
        float omega = 2.0f * 3.14159265f * PITCH_UP_TUNE_FREQ_HZ;
        float tune_pos_ref = PITCH_UP_TUNE_AMPLITUDE_DEG * sinf(omega * tune_t);
        float tune_vel_ref = PITCH_UP_TUNE_AMPLITUDE_DEG * omega * cosf(omega * tune_t);
        float tune_acc_ref = -PITCH_UP_TUNE_AMPLITUDE_DEG * omega * omega * sinf(omega * tune_t);

        pitch_up_axis.pos_fb_deg = pitch_x_base; // 浣跨敤base-relative浣嶇疆鍙嶉
        pitch_up_axis.vel_fb_deg_s = pitch_v_base_lpf;
        pitch_up_axis.extra_ff_nm = pitch_up_ff_g;
        pitch_up_axis.control.mit_kp = PITCH_UP_MIT_KP;
        pitch_up_axis.control.mit_kd = PITCH_UP_MIT_KD;
        Axis_SetReference(&pitch_up_axis, tune_pos_ref, tune_vel_ref, tune_acc_ref);
        Axis_Update(&pitch_up_axis, now_s);
#else // 姝ｅ父鎺у埗
        pitch_up_axis.pos_fb_deg = pitch_up_motor->measure.total_angle;
        pitch_up_axis.vel_fb_deg_s = pitch_v_base_lpf;
        pitch_up_axis.extra_ff_nm = pitch_up_ff_g;

        uint8_t direct_mode = (gimbal_cmd_recv.manual_direct_ref_derivatives && pitch_v_ref_valid);
        float vel_ref = direct_mode ? pitch_v_ref
                                    : (pitch_ref_speed_valid ? pitch_v_ref : NAN);

        Axis_SetReference(&pitch_up_axis, pitch_up_joint_target_deg,
                          vel_ref, pitch_ref_ddot_deg_s2);

        pitch_up_axis.control.mit_kp = PITCH_UP_MIT_KP;
        pitch_up_axis.control.mit_kd = PITCH_UP_MIT_KD;
        Axis_Update(&pitch_up_axis, now_s);
#endif
    }

    /********************************************************************** */
    /******************* pitch_down璁＄畻/娴嬭瘯璁＄畻 *************************** */
    /********************************************************************** */
    if (pitch_down_enable_mit)
    {
        pitch_down_axis.pos_fb_deg = pitch_down_motor->measure.position;
        pitch_down_axis.vel_fb_deg_s = pitch_down_motor->measure.velocity;

        if (!isfinite(pitch_down_joint_target_deg))
            pitch_down_joint_target_deg = pitch_down_motor->measure.position;
        if (pitch_down_joint_target_deg > pitch_down_motor->pos_limit_max)
            pitch_down_joint_target_deg = pitch_down_motor->pos_limit_max;
        if (pitch_down_joint_target_deg < pitch_down_motor->pos_limit_min)
            pitch_down_joint_target_deg = pitch_down_motor->pos_limit_min;

        // --- 閫熷害瑙勫垝锛氬叧浜庝綅缃宸殑鍒嗘绾挎€у嚱鏁?---
        //   |err| > DECEL_START(15掳) : vel_ref = sign(err) * MAX_VEL(240掳/s)    宸¤埅
        //   2掳 < |err| 鈮?15掳        : vel_ref = 绾挎€ф枩鍧?MAX_VEL 鈫?0           鍑忛€?
        //   |err| 鈮?2掳              : vel_ref = 0                               姝诲尯
        float pd_err = pitch_down_joint_target_deg - pitch_down_axis.pos_fb_deg;
        float pd_abs_err = fabsf(pd_err);
        float pd_vel_ref = 0.0f;
        if (pd_abs_err > PITCH_DOWN_DEADBAND_DEG)
        {
            float ratio = (pd_abs_err - PITCH_DOWN_DEADBAND_DEG) / (PITCH_DOWN_DECEL_START_DEG - PITCH_DOWN_DEADBAND_DEG);
            if (ratio > 1.0f)
                ratio = 1.0f;
            pd_vel_ref = (pd_err > 0.0f ? 1.0f : -1.0f) * PITCH_DOWN_REF_MAX_VEL_DEG_S * ratio;
        }

        // 缁存寔鐩寸珛鍋忕疆 + 涓妏itch鍙嶅簲鍔涚煩鍓嶉锛堝弽浣滅敤鍔涜ˉ鍋匡級
        pitch_down_axis.extra_ff_nm = PITCH_DOWN_UPHOLD_TORQUE_NM - PITCH_DOWN_PITCH_UP_TORQUE_COUPLING_GAIN * pitch_up_axis.total_torque_nm;

        // vel_ref 涓烘湁闄愬€硷紝缁曡繃 Axis 鐨勬椂闂村熀閫熷害瑙勫垝鍣?
        Axis_SetReference(&pitch_down_axis, pitch_down_joint_target_deg, pd_vel_ref, 0.0f);

        pitch_down_axis.control.mit_kp = PITCH_DOWN_MIT_KP;
        pitch_down_axis.control.mit_kd = PITCH_DOWN_MIT_KD;
        Axis_Update(&pitch_down_axis, now_s);
    }
    else
    {
        pitch_down_axis.extra_ff_nm = 0.0f;
    }

    /********************************************************************** */
    /******************************** 杈撳嚭 ********************************* */
    /********************************************************************** */
    // === 鍙戦€佺粰瑙嗚 ===
    VisionSetAltitude(gimba_IMU_data->Yaw, pitch_x_base,
                      roll, pitch_down_motor->measure.position);
    VisionSetGimbalSpeed(pitch_v_base / RAD_2_DEGREE, gimba_IMU_data->Gyro[2], gimba_IMU_data->Gyro[0]);

    // === 鍙戦€佺粰搴曠洏 ===
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = gimba_IMU_data->Yaw;
    gimbal_feedback_data.yaw_single_angle = yaw_motor->measure.position;
    gimbal_feedback_data.pitch_up_angle = pitch_up_motor->measure.total_angle;
    gimbal_feedback_data.pitch_down_angle = pitch_down_motor->measure.position;
    gimbal_feedback_data.pitch_base_relative_angle = pitch_x_base;
    gimbal_feedback_data.roll = roll;
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);

    // === 鍙戦€佺粰鐢垫満setref ===
    // yaw
    if (yaw_enable_mit)
    {
        RSMotorSetRef(yaw_motor, YAW_TORQUE_DIR * yaw_axis.total_torque_nm);
    }

    // pitch_up
    if (pitch_up_enable_mit)
    {
#if PITCH_UP_CALIBRATE == ON || PITCH_UP_MODIFY == ON
        // 鏍囧畾/璋冨弬妯″紡鑷姩浣胯兘杈撳嚭锛堥樆鎶?鍓嶉锛屾湁鏁堝姏鐭?= impedance + ff锛?
        DMMotorSetRef(pitch_up_motor, pitch_up_axis.impedance_torque_nm);
#else
        DMMotorSetRef(pitch_up_motor, pitch_up_axis.impedance_torque_nm);
#endif
    }

    // pitch_down
    if (pitch_down_enable_mit)
    {
        float pitch_down_cmd = pitch_down_axis.total_torque_nm;
        if (!isfinite(pitch_down_cmd))
            pitch_down_cmd = 0.0f;
        DMMotorSetRef(pitch_down_motor, PITCH_DOWN_TORQUE_DIR * pitch_down_cmd);
        // DMMotorSetRef(pitch_down_motor, 0.001); // 娴嬭瘯浜嗭紝褰撳墠杈撳嚭姝ｇ殑鐢垫祦鍊硷紝浜戝彴鍚戜笂
    }
    else
    {
        DMMotorSetRef(pitch_down_motor, 0.0f);
    }

    // === 璋冭瘯杈撳嚭鍙婂叾浠栧鐞?===
    float dbg_floats[12] = {0};
    {
#if YAW_CALIBRATE == ON
#if YAW_CALIB_MODE == YAW_CALIB_MODE_VEL_SINE_TORQUE
        dbg_floats[0] = yaw_x_ref_dbg;             // target speed (deg/s)
        dbg_floats[1] = yaw_x_fb_dbg;              // actual speed (deg/s)
        dbg_floats[2] = calib_debug_acc_deg_s2;    // target acceleration (deg/s^2)
        dbg_floats[3] = calib_debug_torque_nm;     // target torque (Nm)
        dbg_floats[4] = DWT_GetTimeline_ms();      // timestamp (ms)
#else
        dbg_floats[0] = yaw_axis.pos_fb_deg;      // 浣嶇疆鍝嶅簲 (掳)
        dbg_floats[1] = yaw_axis.vel_fb_deg_s;    // 閫熷害鍝嶅簲 (掳/s)
        dbg_floats[2] = yaw_axis.total_torque_nm; // chirp杈撳叆鍔涚煩 (Nm)
        dbg_floats[3] = calib_debug_freq_hz;      // 褰撳墠鎵棰戠巼 (Hz)
        dbg_floats[4] = DWT_GetTimeline_ms();     // 鏃堕棿鎴?(ms)
#endif
#elif YAW_MODIFY == ON
        dbg_floats[0] = yaw_x_ref_dbg;             // target speed (deg/s)
        dbg_floats[1] = yaw_x_fb_dbg;              // actual speed (deg/s)
        dbg_floats[2] = calib_debug_acc_deg_s2;    // target acceleration (deg/s^2)
        dbg_floats[3] = calib_debug_torque_nm;     // output torque (Nm)
        dbg_floats[4] = DWT_GetTimeline_ms();      // timestamp (ms)
#elif PITCH_UP_CALIBRATE == ON
#if PITCH_UP_CALIB_STEP == 1
        dbg_floats[0] = pitch_x_base;                  // 骞宠　浣嶇疆
        dbg_floats[1] = pitch_v_base_lpf;              // 閫熷害锛堥潤姝㈠簲涓?锛?
        dbg_floats[2] = PITCH_UP_CALIB_TORQUE_TEST_NM; // 鏂藉姞娴嬭瘯鍔涚煩
        dbg_floats[3] = pitch_up_axis.total_torque_nm; // 鎬昏緭鍑哄姏鐭?
#elif PITCH_UP_CALIB_STEP == 2
        dbg_floats[0] = pitch_x_base;                              // 浣嶇疆鍝嶅簲
        dbg_floats[1] = pitch_v_base_lpf;                          // 閫熷害鍝嶅簲
        dbg_floats[2] = pitch_up_axis.extra_ff_nm - pitch_up_ff_g; // chirp杈撳叆鍔涚煩
        dbg_floats[3] = pitch_up_axis.total_torque_nm;             // 鎬昏緭鍑哄姏鐭?
        dbg_floats[4] = calib_debug_freq_hz;                       // 褰撳墠鎵棰戠巼 (Hz)
#endif
#elif PITCH_UP_MODIFY == ON
        dbg_floats[0] = pitch_up_axis.pos_ref_deg;   // 璁惧畾浣嶇疆
        dbg_floats[1] = pitch_x_base;                // 瀹為檯浣嶇疆
        dbg_floats[2] = pitch_up_axis.vel_ref_deg_s; // 璁惧畾閫熷害
        dbg_floats[3] = pitch_v_base_lpf;            // 瀹為檯閫熷害
#else
        dbg_floats[0] = yaw_x_ref_dbg;            // 璁惧畾浣嶇疆 (掳)
        dbg_floats[1] = yaw_x_fb_dbg;             // 瀹為檯浣嶇疆 (掳)
        dbg_floats[2] = yaw_axis.vel_ref_deg_s;   // 璁惧畾閫熷害 (掳/s)
        dbg_floats[3] = yaw_axis.vel_fb_deg_s;    // 瀹為檯閫熷害 (掳/s)
        dbg_floats[4] = yaw_axis.total_torque_nm; // 鎬昏緭鍑哄姏鐭?(Nm)
#endif
    }
#if YAW_CALIBRATE == ON || YAW_MODIFY == ON || PITCH_UP_CALIBRATE == ON || PITCH_UP_MODIFY == ON
    DebugUart6_SetFloats(dbg_floats, 5);
#else
    DebugUart6_SetFloats(dbg_floats, 12);
#endif
    static uint32_t last_debug_uart6_ms = 0U;
    uint32_t now_ms = DWT_GetTimeline_ms();
    uint16_t debug_period_ms = DebugUart6_GetPeriodMs();
    if (debug_period_ms == 0U || (uint32_t)(now_ms - last_debug_uart6_ms) >= debug_period_ms)
    {
        last_debug_uart6_ms = now_ms;
        DebugUart6_SendOnce();
    }
}
