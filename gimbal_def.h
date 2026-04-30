/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#pragma once // 鍙互鐢?pragma once浠ｆ浛#ifndef ROBOT_DEF_H(header guard)
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

/* 寮€鍙戞澘绫诲瀷瀹氫箟,鐑у綍鏃舵敞鎰忎笉瑕佸紕閿欏搴斿姛鑳?淇敼瀹氫箟鍚庨渶瑕侀噸鏂扮紪璇?鍙兘瀛樺湪涓€涓畾涔? */
#define GIMBAL_BOARD // 鍗曟澘鎺у埗鏁磋溅
// #define CHASSIS_BOARD //搴曠洏鏉?// #define GIMBAL_BOARD  //浜戝彴鏉?
#define VISION_USE_VCP // 浣跨敤铏氭嫙涓插彛鍙戦€佽瑙夋暟鎹?// #define VISION_USE_UART // 浣跨敤涓插彛鍙戦€佽瑙夋暟鎹?
/* 鏈哄櫒浜洪噸瑕佸弬鏁板畾涔?娉ㄦ剰鏍规嵁涓嶅悓鏈哄櫒浜鸿繘琛屼慨鏀?娴偣鏁伴渶瑕佷互.0鎴杅缁撳熬,鏃犵鍙蜂互u缁撳熬 */
// 浜戝彴鍙傛暟
#define YAW_CHASSIS_ALIGN_ECD 5980          // 浜戝彴鍜屽簳鐩樺榻愭寚鍚戠浉鍚屾柟鍚戞椂鐨勭數鏈虹紪鐮佸櫒鍊?鑻ュ浜戝彴鏈夋満姊版敼鍔ㄩ渶瑕佷慨鏀?2711  //2711 //5210
#define YAW_ECD_GREATER_THAN_4096 1         // 0 // ALIGN_ECD鍊兼槸鍚﹀ぇ浜?096,鏄负1,鍚︿负0;鐢ㄤ簬璁＄畻浜戝彴鍋忚浆瑙掑害
#define PITCH_HORIZON_ECD 3412              // 浜戝彴澶勪簬姘村钩浣嶇疆鏃剁紪鐮佸櫒鍊?鑻ュ浜戝彴鏈夋満姊版敼鍔ㄩ渶瑕佷慨鏀?#define PITCH_MAX_ANGLE 0                   // 浜戝彴绔栫洿鏂瑰悜鏈€澶ц搴?(娉ㄦ剰鍙嶉濡傛灉鏄檧铻轰华锛屽垯濉啓闄€铻轰华鐨勮搴?
#define PITCH_MIN_ANGLE 0                   // 浜戝彴绔栫洿鏂瑰悜鏈€灏忚搴?(娉ㄦ剰鍙嶉濡傛灉鏄檧铻轰华锛屽垯濉啓闄€铻轰华鐨勮搴?
#define PITCH_DOWN_DEPLOY_REF 57.012f       // 灞曞紑鐘舵€佷笅涓媝itch鐩爣瑙?#define PITCH_UP_HORIZONTAL_JOINT_DEG 62.2f // 灞曞紑涓斾笂pitch姘村钩鏃剁殑涓妏itch鍏宠妭瑙?// 鏈烘瀯鍑犱綍甯搁噺锛氫粎鎻忚堪鈥滃睍寮€浣嶅Э + 涓妏itch姘村钩鈥濇椂涓婁笅pitch鍏宠妭鐨勫嚑浣曞樊鍊硷紝浠呯敤浜?DH/FK/IK 鍏崇郴銆?// 涓嶅弬涓?base-relative pitch 娴嬮噺闆跺亸鏍囧畾锛沚ase-relative 鍧愭爣瀹氫箟浣跨敤涓嬮潰鐨?PITCH_BASE_RELATIVE_* 瀹忋€?#define PITCH_UP_GEOMETRY_OFFSET_DEG (PITCH_UP_HORIZONTAL_JOINT_DEG - PITCH_DOWN_DEPLOY_REF)
// base-relative pitch 鏍囧畾杈撳叆/鎺ㄥ锛堟帶鍒堕摼/娴嬮噺閾剧粺涓€浣跨敤杩欎竴濂楀畯锛?// 娉ㄦ剰锛氳繖閲岀殑鏈烘鍋忕疆鏈嶅姟浜?base-relative pitch 娴嬮噺/鎺у埗鍧愭爣瀹氫箟锛?// 涓嶇瓑鍚屼簬涓婇潰鐨勬満鏋勫嚑浣曞樊鍊?PITCH_UP_GEOMETRY_OFFSET_DEG銆?#define PITCH_CALIB_DEPLOY_PITCH_DOWN_FEEDBACK_DEG 73.54f      // 浼稿睍鐘舵€佷笅涓媝itch鐢垫満瀹炴祴鍙嶉
#define PITCH_CALIB_DEPLOY_LEVEL_PITCH_UP_FEEDBACK_DEG 116.03f // 浼稿睍鐘舵€佷笅涓妏itch姘村钩鏃剁殑涓妏itch鐢垫満瀹炴祴鍙嶉
#define PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG 5.84f        // base-relative pitch 娴嬮噺/鎺у埗閾句娇鐢ㄧ殑鏈烘鍋忕疆
#define PITCH_BASE_RELATIVE_CALIB_TARGET_MEAS_DEG 0.0f         // 璇ユ爣瀹氬Э鎬佷笅鏈熸湜 gimbal_base_relative_pitch_meas

// 鎺ㄥ锛?// target_meas = 涓妏itch鍙嶉 - 涓媝itch鍙嶉 - 鏈烘鍋忕疆 - 闆跺亸鏍囧畾鍊?// => 闆跺亸鏍囧畾鍊?= 涓妏itch鍙嶉 - 涓媝itch鍙嶉 - 鏈烘鍋忕疆 - target_meas
// 浠ュ綋鍓嶉粯璁よ緭鍏ュ畯涓轰緥锛?7.14 - 63.74 - 4.34 - 0.0 = 9.06 deg
#define PITCH_BASE_RELATIVE_MEAS_BIAS_DEG               \
    ((PITCH_CALIB_DEPLOY_LEVEL_PITCH_UP_FEEDBACK_DEG) - \
     (PITCH_CALIB_DEPLOY_PITCH_DOWN_FEEDBACK_DEG) -     \
     (PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG))
#define PITCH_BASE_RELATIVE_ZERO_OFFSET_CALIB_RESULT_DEG \
    ((PITCH_BASE_RELATIVE_MEAS_BIAS_DEG) - (PITCH_BASE_RELATIVE_CALIB_TARGET_MEAS_DEG))

// pitch_ref 鍛戒护鍖呯粶锛堝崟浣嶅害锛岀浉瀵逛簯鍙板熀搴э級
// - pitch_ref = 0 瀵瑰簲鈥滃睍寮€涓旀按骞斥€濆Э鎬?// - 杩欓噷瀹氫箟鐨勬槸 app 灞傚叡浜殑 pitch_ref 杈撳叆鍖呯粶锛沢imbal 渚т粛淇濈暀鐙珛鐨?IK 鏄犲皠涓庣數鏈虹粷瀵硅瀹夊叏闄愪綅
#define PITCH_REF_CMD_LIMIT_UPPER_DEG 30.0f
#define PITCH_REF_CMD_LIMIT_LOWER_DEG -15.0f

// 鍙戝皠鍙傛暟
#define ONE_BULLET_DELTA_ANGLE 30    // 鍙戝皠涓€鍙戝脊涓告嫧鐩樿浆鍔ㄧ殑璺濈,鐢辨満姊拌璁″浘绾哥粰鍑?#define REDUCTION_RATIO_LOADER 25.6f // 鏂版嫧鐩樿浆涓€鍦?508鐢垫満杞?5.6鍦?#define NUM_PER_CIRCLE 12            // 鎷ㄧ洏涓€鍦堢殑瑁呰浇閲?// 鏈哄櫒浜哄簳鐩樹慨鏀圭殑鍙傛暟,鍗曚綅涓簃m(姣背)
#define WHEEL_BASE 376.5857439      // 绾靛悜杞磋窛(鍓嶈繘鍚庨€€鏂瑰悜)
#define TRACK_WIDTH 376.5857439     // 妯悜杞窛(宸﹀彸骞崇Щ鏂瑰悜)
#define CENTER_GIMBAL_OFFSET_X 0    // 浜戝彴鏃嬭浆涓績璺濆簳鐩樺嚑浣曚腑蹇冪殑璺濈,鍓嶅悗鏂瑰悜,浜戝彴浣嶄簬姝ｄ腑蹇冩椂榛樿璁句负0
#define CENTER_GIMBAL_OFFSET_Y 0    // 浜戝彴鏃嬭浆涓績璺濆簳鐩樺嚑浣曚腑蹇冪殑璺濈,宸﹀彸鏂瑰悜,浜戝彴浣嶄簬姝ｄ腑蹇冩椂榛樿璁句负0
#define RADIUS_WHEEL 105            // 杞瓙鍗婂緞
#define REDUCTION_RATIO_WHEEL 19.0f // 鐢垫満鍑忛€熸瘮,鍥犱负缂栫爜鍣ㄩ噺娴嬬殑鏄浆瀛愮殑閫熷害鑰屼笉鏄緭鍑鸿酱鐨勯€熷害鏁呴渶杩涜杞崲

#define GYRO2GIMBAL_DIR_YAW 1    // 闄€铻轰华鏁版嵁鐩歌緝浜庝簯鍙扮殑yaw鐨勬柟鍚?1涓虹浉鍚?-1涓虹浉鍙?#define GYRO2GIMBAL_DIR_PITCH -1 // 闄€铻轰华鏁版嵁鐩歌緝浜庝簯鍙扮殑pitch鐨勬柟鍚?1涓虹浉鍚?-1涓虹浉鍙?#define GYRO2GIMBAL_DIR_ROLL 1   // 闄€铻轰华鏁版嵁鐩歌緝浜庝簯鍙扮殑roll鐨勬柟鍚?1涓虹浉鍚?-1涓虹浉鍙?
#define PITCH_INERTIA 0.0190f // pitch杞姩鎯噺锛宬g*m^2锛岀敱4-12Hz鎵棰戝搷鏍囧畾锛?-6Hz:0.0186, 6-8:0.0181, 8-10:0.0212, 10-12:0.0200锛?#define YAW_INERTIA 0.0088f   // yaw杞姩鎯噺锛宬g*m^2
#define PITCH_REF_MAX_VEL_DEG_S 480.0f
#define PITCH_REF_MAX_ACC_DEG_S2 2000.0f
#define YAW_REF_MAX_VEL_DEG_S 720.0f
#define YAW_REF_MAX_ACC_DEG_S2 1100.0f

// 妫€鏌ユ槸鍚﹀嚭鐜颁富鎺ф澘瀹氫箟鍐茬獊,鍙厑璁镐竴涓紑鍙戞澘瀹氫箟瀛樺湪,鍚﹀垯缂栬瘧浼氳嚜鍔ㄦ姤閿?#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#pragma pack(1) // 鍘嬬缉缁撴瀯浣?鍙栨秷瀛楄妭瀵归綈,涓嬮潰鐨勬暟鎹兘鍙兘琚紶杈?/* -------------------------鍩烘湰鎺у埗妯″紡鍜屾暟鎹被鍨嬪畾涔?------------------------*/
/**
 * @brief 杩欎簺鏋氫妇绫诲瀷鍜岀粨鏋勪綋浼氫綔涓篊MD鎺у埗鏁版嵁鍜屽悇搴旂敤鐨勫弽棣堟暟鎹殑涓€閮ㄥ垎
 *
 */
// 鏈哄櫒浜虹姸鎬?typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

// 搴旂敤鐘舵€?typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 浜戝彴鐘舵€佹灇涓?typedef enum
{
    GIMBAL_ALIVE = 0, // 浜戝彴姝ｅ父
    GIMBAL_DEAD,      // 浜戝彴姝讳骸
} Gimbal_State_e;

// 搴曠洏妯″紡璁剧疆
/**
 * @brief 鍚庣画鑰冭檻淇敼涓轰簯鍙拌窡闅忓簳鐩?鑰屼笉鏄搴曠洏鍘昏拷浜戝彴,浜戝彴鐨勬儻閲忔瘮搴曠洏灏?
 *
 */
typedef enum : uint8_t
{
    CHASSIS_ZERO_FORCE = 0,    // 鐢垫祦闆惰緭鍏?    CHASSIS_FIND_ZERO,         // 闆剁偣鏌ユ壘
    CHASSIS_ROTATE,            // 灏忛檧铻烘ā寮?    CHASSIS_NO_FOLLOW,         // 涓嶈窡闅忥紝鍏佽鍏ㄥ悜骞崇Щ
    CHASSIS_FOLLOW_GIMBAL_YAW, // 璺熼殢妯″紡锛屽簳鐩樺彔鍔犺搴︾幆鎺у埗
} chassis_mode_e;

// 杩囨礊妯″紡璁剧疆
typedef enum
{
    HOLE_PASSING_OFF = 0, // 涓嶅湪杩囨礊妯″紡
    HOLE_PASSING_ON,      // 鍦ㄨ繃娲炴ā寮?} hole_passing_mode_e;

// 浜戝彴妯″紡璁剧疆
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 鐢垫祦闆惰緭鍏?    GIMBAL_FREE_MODE,      // 浜戝彴鑷敱杩愬姩妯″紡,鍗充笌搴曠洏鍒嗙(搴曠洏姝ゆ椂搴斾负NO_FOLLOW)鍙嶉鍊间负鐢垫満total_angle;浼间箮鍙互鏀逛负鍏ㄩ儴鐢↖MU鏁版嵁?
    GIMBAL_GYRO_MODE,      // 浜戝彴闄€铻轰华鍙嶉妯″紡,鍙嶉鍊间负闄€铻轰华pitch,total_yaw_angle,搴曠洏鍙互涓哄皬闄€铻哄拰璺熼殢妯″紡
} gimbal_mode_e;

// 浜戝彴鍏蜂綋鎺у埗妯″紡
typedef enum
{
    GIMBAL_CONTROL_REMOTE, // 閬ユ帶鍣ㄦ嫧鏉嗘帶鍒朵簯鍙?    GIMBAL_CONTROL_MOUSE,  // 榧犳爣鎺у埗浜戝彴
    GIMBAL_CONTROL_VISION  // 瑙嗚鎺у埗浜戝彴
} GimbalControlMode_e;

typedef enum
{
    VISION_OFF,
    VISION_ON
} vision_mode_e;

// 鍙戝皠妯″紡璁剧疆
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;
typedef enum
{
    FRICTION_OFF = 0, // 鎽╂摝杞叧闂?    FRICTION_ON,      // 鎽╂摝杞紑鍚?} friction_mode_e;

typedef enum
{
    LID_OPEN = 0, // 寮硅埍鐩栨墦寮€
    LID_CLOSE,    // 寮硅埍鐩栧叧闂?} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 鍋滄鍙戝皠
    LOAD_REVERSE,   // 鍙嶈浆
    LOAD_1_BULLET,  // 鍗曞彂
    LOAD_3_BULLET,  // 涓夊彂
    LOAD_BURSTFIRE, // 杩炲彂
} loader_mode_e;

// 鍔熺巼闄愬埗,浠庤鍒ょ郴缁熻幏鍙?鏄惁鏈夊繀瑕佷繚鐣?
typedef struct
{ // 鍔熺巼鎺у埗
    float chassis_power_mx;
} Chassis_Power_Data_s;

/* ----------------CMD搴旂敤鍙戝竷鐨勬帶鍒舵暟鎹?搴斿綋鐢眊imbal/chassis/shoot璁㈤槄---------------- */
/**
 * @brief 瀵逛簬鍙屾澘鎯呭喌,閬ユ帶鍣ㄥ拰pc鍦ㄤ簯鍙?瑁佸垽绯荤粺鍦ㄥ簳鐩? *
 */
// cmd鍙戝竷鐨勫簳鐩樻帶鍒舵暟鎹?鐢眂hassis璁㈤槄
typedef struct
{
    // 鎺у埗閮ㄥ垎
    int16_t vx;         // 鍓嶈繘鏂瑰悜閫熷害
    int16_t vy;         // 妯Щ鏂瑰悜閫熷害
    float offset_angle; // 搴曠洏鍜屽綊涓綅缃殑澶硅
    chassis_mode_e chassis_mode;
    // UI閮ㄥ垎
    uint8_t vision_mode : 1;       // 瑙嗚鎺у埗妯″紡:(鍏抽棴1:寮€鍚?
    uint8_t hole_passing_mode : 1; // 杩囨礊妯″紡 (0:闈炶繃娲?1:杩囨礊)
    uint8_t key_shift : 1;         // 鐢ㄤ簬鎸変綇shift閿疄鐜拌秴鍔熺巼,鏆傛湭瀹炵幇
    uint8_t friction_mode : 1;     // 鎽╂摝杞ā寮?鐢ㄤ簬UI鏄剧ず褰撳墠鏄惁鍦ㄥ彂灏?胃鍏抽棴1寮€鍚?
    uint8_t load_mode : 3;         // 鎷ㄧ洏妯″紡(瀵瑰簲鍏舵灇涓惧€?//灏勫嚮妯″紡e:鍏抽棴1:鍙嶈浆2:鍗曞彂3:涓夊彂4:杩炲彂
    uint8_t shoot_rate : 4;        // 灏勯
    // uint8_t heat;                  // 褰撳墠鐑噺   10鍊嶅悗鐨勫€?} Chassis_Ctrl_Cmd_s;

// cmd鍙戝竷鐨勪簯鍙版帶鍒舵暟鎹?鐢眊imbal璁㈤槄
// 杩欐槸 cmd/gimbal 闂村叧浜庡弬鑰冭建杩硅涔夌殑鍞竴鍏变韩鎺ュ彛锛?// - yaw_ref / yaw_ref_dot / yaw_ref_ddot 瀵瑰簲涓栫晫绯?yaw 鍙傝€冭建杩?// - pitch_ref / pitch_ref_dot / pitch_ref_ddot 瀵瑰簲鐩稿浜戝彴鍩哄骇鐨?pitch 鍙傝€冭建杩?// - pitch_down_ref 浠呯敤浜庝笅pitch鏀剁撼/灞曞紑绛夋満鏋勪綅濮挎帶鍒讹紝涓嶆壙鎷呮€讳綋鐬勫噯 pitch 璇箟
// - pitch_base_relative_zero_offset_deg 涓?cmd 涓嬪彂缁?gimbal 鐨?base-relative pitch 娴嬮噺闆跺亸缁撴灉锛?//   涓?PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG 涓€璧峰畾涔夋祴閲?鎺у埗閾惧潗鏍囷紝涓嶇瓑鍚屼簬鏈烘瀯鍑犱綍甯搁噺 PITCH_UP_GEOMETRY_OFFSET_DEG
// - gimbal 灞傚彧娑堣垂杩欎簺鍏变韩鍙傝€冿紝涓嶅尯鍒嗗叾鏉ユ簮鏄瑙夎繕鏄汉宸ユ帶鍒?typedef struct
{ // 浜戝彴瑙掑害鎺у埗鍙傝€?    // Unit contract shared by cmd and gimbal:
    // yaw_ref / pitch_ref / pitch_down_ref: deg.
    // yaw_ref_dot / pitch_ref_dot: rad/s.
    // yaw_ref_ddot / pitch_ref_ddot: rad/s^2.
    float yaw_ref;                             // 涓栫晫绯荤洰鏍噛aw瑙掑害
    float pitch_down_ref;                      // 涓媝itch鐩爣瑙掑害,浠呯敤浜庢敹绾?灞曞紑绛夋満鏋勪綅濮挎帶鍒?    float pitch_ref;                           // 鐩稿浜戝彴鍩哄骇鐨勭洰鏍囨€讳綋pitch瑙掑害锛堝嵆涓妏itch鐩稿浜戝彴鍩哄骇锛?    float pitch_base_relative_zero_offset_deg; // 鐩稿浜戝彴鍩哄骇pitch娴嬮噺闆跺亸鏍囧畾鍊?    float chassis_rotate_wz;

    float pitch_ref_dot; // 鐩稿浜戝彴鍩哄骇鐨勬€讳綋pitch鐩爣瑙掗€熷害
    float yaw_ref_dot;   // yaw鐩爣瑙掗€熷害

    float pitch_ref_ddot;                  // 鐩稿浜戝彴鍩哄骇鐨勬€讳綋pitch鐩爣瑙掑姞閫熷害
    float yaw_ref_ddot;                    // yaw鐩爣瑙掑姞閫熷害
    uint8_t manual_direct_ref_derivatives; // 1:鍏佽鏇寸洿鎺ヤ娇鐢╮ef瀵兼暟/鍔犻€熷害鍓嶉(瑙嗚), 0:浠嶈窡闅忔暣褰ef_dot浣嗗鐩存帴瀵兼暟鏇翠繚瀹?
    float yaw_total_angle;         // 浜戝彴鐨勭粷瀵箉aw鎬昏搴?鏉ヨ嚜搴曠洏鍙嶉锛堥€愰缂栫爜鍣級
    uint8_t follow_complete_flag;  // 璺熼殢瀹屾垚鏍囧織,鐢卞簳鐩樺弽棣?鐢ㄤ簬杩囨礊妯″紡涓嬬殑杩囨浮鎺у埗
    uint8_t pitch_control_enabled; // 1:鍏佽pitch鐢垫満浣胯兘骞惰緭鍑? 0:淇濇寔涓婁笅pitch澶辫兘
    hole_passing_mode_e hole_passing_mode;
    gimbal_mode_e gimbal_mode;

    uint8_t reset_seq; // 閲嶇疆搴忓彿,瑙﹀彂涓€娆¤嚜澧炰竴娆?璁㈤槄鏂归€氳繃搴忓彿鍙樺寲鎵ц涓€娆￠噸缃姩浣?} Gimbal_Ctrl_Cmd_s;

// cmd鍙戝竷鐨勫彂灏勬帶鍒舵暟鎹?鐢眘hoot璁㈤槄
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed;   // 寮归€熸灇涓?    int32_t friction_speed_offset; // 鎽╂摝杞€熷害寰皟鍋忕Щ閲?鏉ヨ嚜閬ユ帶鍣ㄧ瓑
    uint8_t rest_heat;             // 褰撳墠鐑噺
    float shoot_rate;              // 杩炵画鍙戝皠鐨勫皠棰?unit per s,鍙?绉?    float actual_bullet_speed;     // 瀹為檯寮归€?    uint8_t robot_level;           // 鏈哄櫒浜虹瓑绾?浠庤鍒ょ郴缁熻幏鍙?    uint8_t game_status;           // 姣旇禌鐘舵€?浠庤鍒ょ郴缁熻幏鍙?} Shoot_Ctrl_Cmd_s;

/* ----------------gimbal/shoot/chassis鍙戝竷鐨勫弽棣堟暟鎹?---------------*/
/**
 * @brief 鐢眂md璁㈤槄,鍏朵粬搴旂敤涔熷彲浠ユ牴鎹渶瑕佽幏鍙?
 *
 */

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD) // 闈炲崟鏉跨殑鏃跺€欏簳鐩樿繕灏唅mu鏁版嵁鍥炰紶(鑻ユ湁蹇呰)
    // attitude_t chassis_imu_data;
#endif
    uint8_t robot_level : 4; // 鏈哄櫒浜虹瓑绾?    uint8_t robot_color : 1; // 瀵规柟鏈哄櫒浜洪鑹?0涓虹孩鑹?1涓鸿摑鑹?    uint8_t follow_complete_flag : 1;
    uint8_t game_status : 1;             // 姣旇禌鐘舵€?    uint16_t shooter_17mm_1_barrel_heat; // 17mm鏋彛鐑噺
    uint8_t initial_speed;               // 瀛愬脊鍒濋€熷害锛堝崟浣嶏細dm/s锛?    int8_t real_vx;                      // 浜戝彴绯粁鏂瑰悜閫熷害 闄や互10鍚庡崟浣?m/s
    int8_t real_vy;                      // 浜戝彴绯粂鏂瑰悜閫熷害 闄や互10鍚庡崟浣?m/s
    // float real_wz;

    // float yaw_total_angle; // 浜戝彴鐨剏aw鎬昏搴﹀弽棣?閫愰缂栫爜鍣?
} Chassis_Upload_Data_s;

typedef struct
{
    attitude_t gimbal_imu_data;
    float yaw_motor_single_round_angle;
    float pitch_up_angle;
    float pitch_down_angle;
    float pitch_base_relative_angle; // 鐩稿浜戝彴鍩哄骇鐨刾itch瀹為檯娴嬮噺鍊?    Gimbal_State_e gimbal_state;     // 浜戝彴瀛樻椿鐘舵€?    float roll;                      // 杞﹁韩roll瑙?鐢ㄤ簬鍒ゆ柇鏄惁缈昏溅

} Gimbal_Upload_Data_s;

typedef struct
{
    uint8_t rest_heat;           // 鍓╀綑鏋彛鐑噺
    Bullet_Speed_e bullet_speed; // 寮归€熼檺鍒?    uint32_t bullet_count;       // 绱鍙戝脊鏁?} Shoot_Upload_Data_s;
#pragma pack() // 寮€鍚瓧鑺傚榻?缁撴潫鍓嶉潰鐨?pragma pack(1)

#endif // !ROBOT_DEF_H
