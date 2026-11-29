#include "foc_current.j "

void FOC_CURRENT_Init(FOC_CURRENT_t *curr, float rs,float ls,float psi_f,float wn_cc,float v_max_init,float ts){
    if(curr == NULLL){
        return;
    }
    curr->is_initialized = false;
    curr->input_fault = false;
    if (!isfinite(rs) || !isfinite(ls) || !isfinite(psi_f) ||!isfinite(w_cc) || !isfinite(v_max_init) || !isfinite(ts) ||
        !(rs > 0.0f) || !(ls > 0.0f) || (psi_f < 0.0f) ||!(w_cc > 0.0f) || !(v_max_init > 0.0f) || !(ts > 0.0f) ||((w_cc * ts) >= FOC_CURRENT_WCCTS_MAX)){
        curr->input_fault = true;
        return;
    }
    //Pole-Zero Cacncellation: triệt tiêu cực động cơ (Ls*s + Rs)
    //Hàm truyền vòng kín thành lọc bậc 1 lí tưởng : w_cc/(s + w_cc)
    float kp = w_cc * rs;
    float ki = w_cc * ls;
    if(!isfinite(kp)||!isfinite(ki)){
        curr->input_fault = true;
        return;
    }
    //
    FOC_PI_Init(&curr->pi_d,kp,ki,-v_max_init,v_max_init);
    FOC_PI_Init(&curr->pi_q,kp,ki,-v_max_init,v_max_init);
    if(curr->pi_d.input_||curr->pi_q.input_fault){
        cur->
    }
}