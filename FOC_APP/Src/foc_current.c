#include "foc_current.h"

void FOC_CURRENT_Init(FOC_CURRENT_t *curr, float rs,float ls,float psi_f,float w_cc,float v_max_init,float ts){
    if(curr == NULL){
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
    FOC_PI_Init(&curr->pi_d,kp,ki,ts,-v_max_init,v_max_init);
    FOC_PI_Init(&curr->pi_q,kp,ki,ts,-v_max_init,v_max_init);
    if(curr->pi_d.input_fault||curr->pi_q.input_fault){
        curr->input_fault = true;
        return;
    }
    curr->rs = rs;
    curr->ls = ls;
    curr->psi_f = psi_f;
    curr->w_cc        = w_cc;
    curr->ts          = ts;
    curr->v_max       = v_max_init;
    curr->mod_max     = FOC_CURRENT_MOD_MAX_DEFAULT;
    curr->decouple_en = true;

    curr->id_meas     = 0.0f;
    curr->iq_meas     = 0.0f;
    curr->ud_pi       = 0.0f;
    curr->uq_pi       = 0.0f;
    curr->ud_ff       = 0.0f;
    curr->uq_ff       = 0.0f;
    curr->ud          = 0.0f;
    curr->uq          = 0.0f;
    curr->u_alpha     = 0.0f;
    curr->u_beta      = 0.0f;

    curr->is_initialized = true;
}

//Hàm bật tắt khử liên kết chéo
void FOC_CURRENT_SetDecoupling(FOC_CURRENT_t *curr,bool enable){
    if(curr == NULL){
        return;
    }
    curr->decouple_en = enable;
}
//
void FOC_CURRENT_Reset(FOC_CURRENT_t *curr){
    if(curr == NULL){
        return;
    }
    if(!curr->is_initialized){
        curr->input_fault = true;
        return;
    }
    FOC_PI_PreloadIntegral(&curr->pi_d, 0.0f);
    FOC_PI_PreloadIntegral(&curr->pi_q, 0.0f);
    if(!curr->pi_d.input_fault||!curr->pi_q.input_fault){
        curr->input_fault = true;
        return;
    }
    curr->id_meas = 0.0f;
    curr->iq_meas = 0.0f;
    curr->ud_pi   = 0.0f;
    curr->uq_pi   = 0.0f;
    curr->ud_ff   = 0.0f;
    curr->uq_ff   = 0.0f;
    curr->ud      = 0.0f;
    curr->uq      = 0.0f;
    curr->u_alpha = 0.0f;
    curr->u_beta  = 0.0f;
}

void FOC_CURRENT_ClearFault(FOC_CURRENT_t *curr){
    if(curr == NULL){
        return;
    }
    curr->input_fault = false;
    if(curr->is_initialized){
        FOC_PI_ClearFault(&curr->pi_d);
        FOC_PI_ClearFault(&curr->pi_q);
    }
}

//Đổi mod_max trong khoảng (0;1]
void FOC_CURRENT_SetModulationLimit(FOC_CURRENT_t *curr,float mod_max){
    if(curr == NULL){
        return;
    }
    if (!curr->is_initialized || !isfinite(mod_max) || !(mod_max > 0.0f) || (mod_max > 1.0f)) {
        curr->input_fault = true;
        return false;
    }
    curr->mod_max = mod_max;
    return;
}
 void FOC_CURRENT_Update(FOC_CURRENT_t *curr, float i_alpha,float i_beta,float id_ref,float iq_ref,float we,float theta_park,float theta_inv_park){

}