#include "FOC_Current.h"

void FOC_Current_Init(FOC_Current_t *curr, float rs,float ls,float psi_f,float w_cc,float ts){
    if(curr == NULL){
        return;
    }
    curr->is_initialized    = false;
    curr->input_fault       = false;
    curr->v_saturated       = false;
    const float mod_default = FOC_CURRENT_MOD_MAX_DEFAULT;
    if (!isfinite(rs) || !isfinite(ls) || !isfinite(psi_f) ||!isfinite(w_cc) || !isfinite(ts) ||!(rs > 0.0f) || !(ls > 0.0f) || 
    (psi_f < 0.0f) || !(w_cc > 0.0f) || !(ts > 0.0f) ||((w_cc * ts) >= FOC_CURRENT_WCCTS_MAX)){
        curr->input_fault = true;
        return;
    }
    //Pole-Zero Cacncellation: triệt tiêu cực động cơ (Ls*s + Rs)
    //Hàm truyền vòng kín thành lọc bậc 1 lí tưởng : w_cc/(s + w_cc)
    float kp = w_cc * ls;       // V/A       (dùng chung cho trục d và q)
    float ki = w_cc * rs;       // V/(A*s)   (dùng chung cho trục d và q)
    float ki_ts = ki * ts;
    if(!isfinite(kp)||!isfinite(ki)||!(isfinite(ki_ts))){
        curr->input_fault = true;
        return;
    } 
    curr->rs          = rs;
    curr->ls          = ls;
    curr->psi_f       = psi_f;
    curr->w_cc        = w_cc;
    curr->ts          = ts;
    curr->mod_max     = mod_default;

    curr->kp          = kp;
    curr->ki          = ki;
    curr->ki_ts       = ki_ts;
    curr->id_int      = 0.0f;
    curr->iq_int      = 0.0f;

    curr->decouple_en = true;
    curr->id_meas     = 0.0f;
    curr->iq_meas     = 0.0f;
    curr->ud_pi       = 0.0f;
    curr->uq_pi       = 0.0f;
    curr->ud_ff       = 0.0f;
    curr->uq_ff       = 0.0f;
    curr->v_max       = 0.0f;
    curr->ud          = 0.0f;
    curr->uq          = 0.0f;
    curr->u_alpha     = 0.0f;
    curr->u_beta      = 0.0f;

    curr->is_initialized = true;
}
//Hàm bật tắt khử liên kết chéo
void FOC_Current_SetDecoupling(FOC_Current_t *curr,bool enable){
    if(curr == NULL){
        return;
    }
    curr->decouple_en = enable;
}
//
void FOC_Current_Reset(FOC_Current_t *curr){
    if(curr == NULL){
        return;
    }
    if(!curr->is_initialized){
        curr->input_fault = true;
        return;
    }

    curr->id_int      = 0.0f;
    curr->iq_int      = 0.0f;
    curr->id_meas     = 0.0f;
    curr->iq_meas     = 0.0f;
    curr->ud_pi       = 0.0f;
    curr->uq_pi       = 0.0f;
    curr->ud_ff       = 0.0f;
    curr->uq_ff       = 0.0f;
    curr->v_max       = 0.0f;
    curr->ud          = 0.0f;
    curr->uq          = 0.0f;
    curr->u_alpha     = 0.0f;
    curr->u_beta      = 0.0f;
    curr->v_saturated = false;
}

void FOC_Current_ClearFault(FOC_Current_t *curr){
    if(curr == NULL){
        return;
    }
    curr->input_fault = false;
}

//Đổi mod_max trong khoảng (0;1]
bool FOC_Current_SetModulationLimit(FOC_Current_t *curr,float mod_max){
    if(curr == NULL){
        return false;
    }
    if (!curr->is_initialized || !isfinite(mod_max) || !(mod_max > 0.0f) || (mod_max > 1.0f)) {
        curr->input_fault = true;
        return false;
    }
    curr->mod_max = mod_max;
    return true;
}
 void FOC_Current_Update(FOC_Current_t *curr, float i_alpha,float i_beta,float id_ref,float iq_ref,float we, float vbus,float theta_park,float theta_inv_park){
    if(curr == NULL){
        return;
    }
   if (!curr->is_initialized || !isfinite(i_alpha) || !isfinite(i_beta) ||!isfinite(id_ref) || !isfinite(iq_ref) ||
        !isfinite(we)|| !isfinite(vbus) || !(vbus > 0.0f) ||!isfinite(theta_park)||(fabsf(theta_park)> FOC_CURRENT_THETA_MAX) ||
        !isfinite(theta_inv_park) || (fabsf(theta_inv_park) > FOC_CURRENT_THETA_MAX) ||!isfinite(curr->mod_max)  || !(curr->mod_max > 0.0f)){
        curr->input_fault = true;
        return;
    }
    //Khối 1. Biến đổi Park tại mốc đo dòng t[k]: (i_alpha,i_beta) ->(id,iq)
    float s_p; 
    float c_p;
    fast_sincos(theta_park,&s_p,&c_p);
    float id = (i_alpha*c_p) + (i_beta*s_p);
    float iq = -(i_alpha*s_p) + (i_beta*c_p);
    //Khối 2. Tính ứng viên tích phân và đầu ra PI cho mạch RL thuần
    float err_d = id_ref - id;
    float err_q = iq_ref - iq;

    float id_i_prev = curr->id_int;
    float iq_i_prev = curr->iq_int;
    //i_cand (candidate: ứng cử viên): ta tính I_cand nhưng chưa ghi đè vào pi_d.integral
    //ta tính trước rồi đến bước 4 nếu điện áp tính vượt ra vòng tròn ta quyết định nên giữ 
    //giá trị này hay đóng băng dùng giá trị cũ.

    //Rời rạc hóa khâu tích phân: I[mới] = I[cũ] + Ki*err*Ts
    float id_i_cand = id_i_prev + (curr->ki_ts * err_d);   
    float iq_i_cand = iq_i_prev + (curr->ki_ts* err_q);
    float ud_pi = (curr->kp * err_d) + id_i_cand;
    float uq_pi = (curr->kp * err_q) + iq_i_cand;
    
    //Khối 3. bù trừ liên kết chéo 
    float ud_ff = 0.0f;  //điện áp bù tiến trên trục d: triệt tiêu số hạng cảm ứng -we.Ls.iq từ trục q tràn sang
    float uq_ff = 0.0f;
    if(curr->decouple_en){
        float w_ls = curr->ls * we;
        ud_ff = -(w_ls * iq);
        uq_ff = (w_ls * id) + we * curr->psi_f;
    }
    //Tổng điện áp yêu cầu chưa kẹp tròn 
    //unsaturated = phần PI + phần bù tiến. Đây là vector sẽ mang đi so với vòng tròn Vmax
    float ud_unsat = ud_pi + ud_ff;
    float uq_unsat = uq_pi + uq_ff;

    //Khối 4. Kẹp điện áp trong vòng tròn và chống anti-windup
    //Tính bình phương biên của pin cấp vào và bình phương vector điện áp yêu cầu
    float v_max = curr->mod_max * FOC_INV_SQRT3 * vbus; //Bán kính lớn nhất của vòng tròn điện áp linear SVPWM (0,95*Vbus/căn3)
    float v_sq = v_max * v_max;  //bình phương biên pin 
    float u_sq = (ud_unsat * ud_unsat) + (uq_unsat * uq_unsat);  //bình phương vector điện áp yêu cầu
    if (!isfinite(v_sq) || !isfinite(u_sq) || !(v_max > 0.0f)) {
        curr->input_fault = true;
        return;
    }

    //Kẹp diện áp hình tròn SVPWM
    float ud, uq;
    float id_i_new, iq_i_new;
    bool saturated;
    //Nhánh bão hòa: kéo vector ud_unsat và uq_unsat về đúng biên tròn v_max
    if(u_sq > v_sq){
        //không thứ nguyên trong (0,1): là tỉ lệ thu nhỏ để kéo đầu mút vector về đúng tròn mà không làm đổi hướng
        float scale = v_max/fast_sqrt(u_sq); 
        ud = ud_unsat * scale;
        uq = uq_unsat * scale;
        //Chỉ cập nhập tích phân nếu sai số kéo ngược chiều tràn 
        id_i_new = ((err_d*(ud_unsat - ud)) < 0.0f) ? id_i_cand : id_i_prev;
        iq_i_new = ((err_q*(uq_unsat - uq)) < 0.0f) ? iq_i_cand : iq_i_prev;
        // Kẹp dự phòng theo v_max mới (chống tích phân cũ vượt Vbus khi pin sụt áp)
        if (id_i_new >  v_max) { id_i_new =  v_max; }
        if (id_i_new < -v_max) { id_i_new = -v_max; }
        if (iq_i_new >  v_max) { iq_i_new =  v_max; }
        if (iq_i_new < -v_max) { iq_i_new = -v_max; }
        saturated = true;
    }else{  //Nhánh tuyến tính 0 phép chia 0 phép căn chỉ cần gán giá trị
        ud        = ud_unsat;
        uq        = uq_unsat;
        id_i_new  = id_i_cand;
        iq_i_new  = iq_i_cand;
        saturated = false;
    }

    //Khối 5: Park ngược ở góc theta của thời điểm điện áp tác động:
    float s_i, c_i;
    if(theta_inv_park == theta_park){
        s_i = s_p;
        c_i = c_p;
    }else{
        fast_sincos(theta_inv_park,&s_i,&c_i);
    }
    float u_alpha = (ud*c_i) - (uq*s_i);
    float u_beta = (ud*s_i) + (uq*c_i);
    // 6. Chốt toàn bộ trạng thái đồng bộ vào struct (u_alpha, u_beta là u_prev cho SMO chu kỳ sau)
    curr->id_int      = id_i_new;
    curr->iq_int      = iq_i_new;
    curr->id_meas     = id;
    curr->iq_meas     = iq;
    curr->ud_pi       = ud_pi;
    curr->uq_pi       = uq_pi;
    curr->ud_ff       = ud_ff;
    curr->uq_ff       = uq_ff;
    curr->v_max       = v_max;
    curr->ud          = ud;
    curr->uq          = uq;
    curr->u_alpha     = u_alpha;
    curr->u_beta      = u_beta;
    curr->v_saturated = saturated;
}