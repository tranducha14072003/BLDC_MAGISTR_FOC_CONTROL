/#ifndef FOC_CURRENT_H
#define FOC_CURRENT_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "foc.math.h"
#include "foc_pid.h"

#ifndef __cplusplus
extern "C" {
#endif

#ifndef FOC_CURRENT_MAX 
#define FOC_CURRENT_MAX  0.4f
#endif

typedef struct{
    //Thông số vật lí motor và thiết kế vòng dòng
    float rs;
    float ls;
    float psi_f;
    float wn_cc; //băng thông vòng dòng 
    float ts;   //Chu kì lấy mẫu 
    float v_max; //Biên độ điện áp tạm của bộ 
    //Hai bộ điều khiển PI cho trục d và q
    FOC_PI_t pi_d //Bộ lọc PI cho trục d
    FOC_PI_t pi_q //Bộ lọc PI cho trục q
    //Trạng thái đo và đầu ra 
    float id_meas;      //Dòng trục d sau Park
    float iq_meas;      //Dòng trục q sau 
    float ud_pi;        //Điện áp thánh phần PI trục d
    float uq_pi;        //Điện áp thành phần PI trục q
    float ud_ff;        //Điện áp bù trừ liên kết chéo trục d
    float uq_ff;        //Điện áp bù trừ liên kết chéo trục q
    float ud;           //Tổng điện áp trục d
    float uq;           //Tổng điện áp trục q
    float u_alpha;      //Điện áp trục alpha sau InvPark
    float u_beta;       //
    //Cờ điều khiển và an toàn
    bool decouple_en;  //Cho phép cộng trù bù tiến
    bool input_fault;
    bool is_initialized;
}FOC_CURRENT_t;

    void FOC_CURRENT_Init(FOC_CURRENT_t *curr, float rs,float ls,float psi_f,float wn_cc,float v_max_init,float ts);
    //Bật tắt khử liên kết chéo 
    void FOC_CURRENT_SetDecoupling(FOC_CURRENT_t *curr,bool decouple_en);
    //Xóa tích phân PI và đưa toàn bộ điện áp ra bằng 
    void FOC_CURRENT_RESET(FOC_CURRENT_t *curr);
    //xóa cờ lỗi trên toàn bộ khối vòng dòng và 2 bộ PI
    void FOC_CURRENT_ClearFault(FOC_CURRENT_t *curr);
    //Cập nhập vòng dòng điện trong ngắt 100kHz
    //i_alpha ,i_beta : dòng thực tế sau Park
    //id_ref, iq_ref: Dòng đặt tham chiếu trên trục d-q
    //we : tốc độ góc ước lượng dành cho bù liên kết chéo
    //theta_park : góc điện tại mốc thời gian đo t[k]
    //theta_inv_park: góc điện tại tâm chu kì PWM t[k] + 1,5*Ts
    void FOC_CURRENT_Update(FOC_CURRENT_t *curr, float i_alpha,float i_beta,float id_ref,float iq_ref,float we,float theta_park,float theta_inv_park);
#ifndef __cplusplus
}
#endif
#endif