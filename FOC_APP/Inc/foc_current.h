#ifndef FOC_Current_H
#define FOC_Current_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "foc_math.h"
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

// Giới hạn rời rạc an toàn: w_cc * ts < 0.4 (~6.3 kHz @ 100 kHz) để giữ dự trữ pha > 55 deg
#ifndef FOC_CURRENT_WCCTS_MAX 
#define FOC_CURRENT_WCCTS_MAX  0.4f
#endif


// Cận góc hợp lệ cho Park / Inverse Park: |theta| <= 7.0 rad (> 2*pi ≈ 6.283)
// Chấp nhận cả [0, 2*pi) lẫn [-pi, pi], đồng thời chặn góc rác chưa wrap (vd. 1e30f)
#ifndef FOC_CURRENT_THETA_MAX
#define FOC_CURRENT_THETA_MAX        7.0f
#endif

// Một nguồn duy nhất (Single Source of Truth) khớp trực tiếp với SVPWM trong foc_math.h
// Thứ tự ưu tiên: SVPWM_DUTY_MARGIN -> SVPWM_MAX_MODULATION -> SVPWM_LIMIT_COEFF -> fallback 0.92f
#ifndef FOC_CURRENT_MOD_MAX_DEFAULT
#if defined(SVPWM_DUTY_MARGIN)
    #define FOC_CURRENT_MOD_MAX_DEFAULT  (1.0f - (2.0f * (SVPWM_DUTY_MARGIN)))
#elif defined(SVPWM_MAX_MODULATION)
    #define FOC_CURRENT_MOD_MAX_DEFAULT  (SVPWM_MAX_MODULATION)
#elif defined(SVPWM_LIMIT_COEFF)
    #define FOC_CURRENT_MOD_MAX_DEFAULT  ((SVPWM_LIMIT_COEFF) * 1.73205080756887729352f)
#else
    #define FOC_CURRENT_MOD_MAX_DEFAULT  0.92f
#endif
#endif

// Hằng số 1 / sqrt(3): bán kính vòng tròn nội tiếp SVPWM tuyến tính (Vmax_lin = Vbus / sqrt(3))
#ifndef FOC_INV_SQRT3
#define FOC_INV_SQRT3                0.57735026918962576451f
#endif

typedef struct{
    //Thông số vật lí motor và thiết kế vòng dòng
    float rs;
    float ls;
    float psi_f;
    float w_cc; //băng thông vòng dòng 
    float ts;   //Chu kì lấy mẫu 
    float mod_max;         // Hệ số điều chế tối đa (0, 1.0], mặc định 0.92f
  
    // --- 2. Hệ số & bộ nhớ tích phân PI nội bộ (biên điện áp kẹp tròn động theo Vbus) ---
    float kp;              // Hệ số tỉ lệ chung cho trục d & q: Kp = w_cc * Ls (V/A)
    float ki;              // Hệ số tích phân chung: Ki = w_cc * Rs (V/(A*s))
    float ki_ts;           // Tích tính sẵn Ki * Ts để tối ưu FPU trong ngắt 100 kHz (V/A)
    float id_int;          // Bộ nhớ tích phân trục d (V)
    float iq_int;          // Bộ nhớ tích phân trục q (V)

    //Trạng thái đo và đầu ra 
    float id_meas;      //Dòng trục d sau Park
    float iq_meas;      //Dòng trục q sau 
    float ud_pi;        //Điện áp thánh phần PI trục d
    float uq_pi;        //Điện áp thành phần PI trục q
    float ud_ff;        //Điện áp bù trừ liên kết chéo trục d
    float uq_ff;  
    float v_max;        // Bán kính điện áp SVPWM khả dụng của chu kỳ gần nhất (V)      
    float ud;           //Tổng điện áp trục d
    float uq;           //Tổng điện áp trục q
    float u_alpha;      //Điện áp trục alpha sau InvPark
    float u_beta;       //

    //Cờ điều khiển và an toàn
    bool v_saturated;     // Cờ báo chu kỳ vừa rồi đã chạm biên tròn điện áp SVPWM
    bool decouple_en;  //Cho phép cộng trù bù tiến
    bool input_fault;
    bool is_initialized;
}FOC_Current_t;

    void FOC_Current_Init(FOC_Current_t *curr, float rs,float ls,float psi_f,float w_cc,float ts);

    //Bật tắt khử liên kết chéo 
    void FOC_Current_SetDecoupling(FOC_Current_t *curr,bool decouple_en);

    //Xóa tích phân PI và đưa toàn bộ điện áp ra bằng 
    void FOC_Current_Reset(FOC_Current_t *curr);

    //xóa cờ lỗi trên toàn bộ khối vòng dòng và 2 bộ PI
    void FOC_Current_ClearFault(FOC_Current_t *curr);
    // Kiểm tra nhanh module đã khởi tạo thành công và không có lỗi (0 overhead trong ngắt 100 kHz)
    static inline bool FOC_Current_IsReady(const FOC_Current_t *curr){
        return (curr != NULL) && curr->is_initialized && !curr->input_fault;
    }
    // Chỉnh hệ số điều chế tối đa mod_max trong (0, 1.0] (mặc định 0.92f)
    bool FOC_Current_SetModulationLimit(FOC_Current_t *curr,float mod_max);

    //Cập nhập vòng dòng điện trong ngắt 100kHz
    //i_alpha ,i_beta : dòng thực tế trước Park
    //id_ref, iq_ref: Dòng đặt tham chiếu trên trục d-q
    //we : tốc độ góc ước lượng dành cho bù liên kết chéo
    //theta_park : góc điện tại mốc thời gian đo t[k]
    //theta_inv_park: góc điện tại tâm chu kì PWM t[k] + 1,5*Ts
    void FOC_Current_Update(FOC_Current_t *curr, float i_alpha,float i_beta,float id_ref,float iq_ref,float we,float vbus,float theta_park,float theta_inv_park);
#ifdef __cplusplus
}
#endif
#endif