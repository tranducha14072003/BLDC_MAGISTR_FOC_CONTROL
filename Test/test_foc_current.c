#include "foc_current.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
static int ok_n=0, bad_n=0;
#define NEAR(name, got, want, tol) do{ double g_=(double)(got), w_=(double)(want); if(fabs(g_-w_)<=(tol)){ok_n++;} else {bad_n++; printf("  SAI  %s: got %.6f want %.6f\n",name,g_,w_);} }while(0)
#define TRUE_(name, c) do{ if(c){ok_n++;} else {bad_n++; printf("  SAI  %s\n",name);} }while(0)
static const double D2R = 3.14159265358979/180.0;
static void mk(FOC_Current_t *c){ FOC_Current_Init(c,0.05f,30e-6f,0.000875f,9424.778f,1e-5f); FOC_Current_SetDecoupling(c,false); FOC_Current_Reset(c);}
int main(void){
  FOC_Current_t c;
  /* ---- Bai 1: Init ---- */
  FOC_Current_Init(&c,0.05f,30e-6f,0.000875f,9424.778f,1e-5f);
  TRUE_("init ok",c.is_initialized&&!c.input_fault); NEAR("kp",c.kp,0.282743,1e-5); NEAR("ki",c.ki,471.239,0.01); NEAR("ki_ts",c.ki_ts,0.00471239,1e-6);
  FOC_Current_Init(&c,0.0f,30e-6f,0.000875f,9424.778f,1e-5f); TRUE_("rs=0 -> fault",c.input_fault&&!c.is_initialized);
  FOC_Current_Init(&c,0.05f,NAN,0.000875f,9424.778f,1e-5f);   TRUE_("ls=NaN -> fault",c.input_fault&&!c.is_initialized);
  FOC_Current_Init(&c,0.05f,30e-6f,-1.0f,9424.778f,1e-5f);    TRUE_("psi=-1 -> fault",c.input_fault&&!c.is_initialized);
  FOC_Current_Init(&c,0.05f,30e-6f,0.0f,9424.778f,1e-5f);     TRUE_("psi=0 -> OK",c.is_initialized&&!c.input_fault);
  FOC_Current_Init(&c,0.05f,30e-6f,0.000875f,30000.0f,1e-5f);TRUE_("wc*ts=0.3 OK",c.is_initialized);
  FOC_Current_Init(&c,0.05f,30e-6f,0.000875f,50000.0f,1e-5f);TRUE_("wc*ts=0.5 -> fault",c.input_fault&&!c.is_initialized);
  FOC_Current_Init(&c,0.05f,30e-6f,0.000875f,9424.778f,1e-5f); FOC_Current_Init(&c,-1.0f,30e-6f,0.000875f,9424.778f,1e-5f);
  TRUE_("re-init hong -> is_initialized=false",!c.is_initialized);
  FOC_Current_ClearFault(&c); FOC_Current_Update(&c,0,0,0,0,0,24,0,0); TRUE_("sau Init hong+ClearFault, Update van tu choi",c.input_fault);
  /* ---- Bai 2 khoi 1: Park ---- */
  struct {float ia,ib,th,id,iq;} P[]={{10,0,0,10,0},{10,0,30,8.660254f,-5.0f},{0,10,90,10,0},{7.0710678f,7.0710678f,45,10,0},{0,10,0,0,10}};
  for(unsigned i=0;i<5;i++){ mk(&c); FOC_Current_Update(&c,P[i].ia,P[i].ib,0,0,0,60,(float)(P[i].th*D2R),(float)(P[i].th*D2R)); NEAR("park id",c.id_meas,P[i].id,2e-4); NEAR("park iq",c.iq_meas,P[i].iq,2e-4);}
  /* ---- khoi 2: PI ung vien (da sua ki=471.2) ---- */
  mk(&c); FOC_Current_Update(&c,0,0,10,0,0,60,0,0); NEAR("ud_pi 10A",c.ud_pi,2.874554,2e-5); NEAR("id_int cand",c.id_int,0.0471239,1e-6);
  mk(&c); FOC_Current_Update(&c,10,0,10,0,0,60,0,0); NEAR("ud_pi ed=0",c.ud_pi,0.0,1e-6);
  mk(&c); FOC_Current_Update(&c,5,0,0,0,0,60,0,0);  NEAR("ud_pi ed=-5",c.ud_pi,-1.437277,2e-5); NEAR("id_int ed=-5",c.id_int,-0.0235620,1e-6);
  /* ---- khoi 3: bu tien ---- */
  FOC_Current_Init(&c,0.05f,30e-6f,0.000875f,9424.778f,1e-5f); FOC_Current_Reset(&c);
  FOC_Current_Update(&c,2,10,2,10,12000,60,0,0); NEAR("ud_ff",c.ud_ff,-3.6,1e-3); NEAR("uq_ff",c.uq_ff,11.22,1e-3);
  FOC_Current_Init(&c,0.05f,30e-6f,0.000875f,9424.778f,1e-5f); FOC_Current_Reset(&c);
  FOC_Current_Update(&c,0,0,0,0,12000,60,0,0); NEAR("uq_ff (id=iq=0)",c.uq_ff,10.5,1e-3);
  /* ---- khoi 4: keo tron ---- */
  mk(&c); c.id_int=-30.0f; c.iq_int=40.0f; FOC_Current_Update(&c,0,0,0,0,0,24,0,0);
  NEAR("v_max",c.v_max,13.1636,1e-3); NEAR("ud keo",c.ud,-7.898,2e-3); NEAR("uq keo",c.uq,10.531,2e-3); TRUE_("saturated",c.v_saturated);
  NEAR("id_int bi ke ve -v_max",c.id_int,-13.1636,1e-3); NEAR("iq_int bi ke ve +v_max",c.iq_int,13.1636,1e-3);
  mk(&c); c.id_int=3.0f; c.iq_int=4.0f; FOC_Current_Update(&c,0,0,0,0,0,24,0,0); NEAR("ud tuyen tinh",c.ud,3,1e-5); NEAR("uq",c.uq,4,1e-5); TRUE_("not saturated",!c.v_saturated);
  /* chong windup: dong q, ff day sat */
  FOC_Current_Init(&c,0.05f,30e-6f,0.000875f,9424.778f,1e-5f); FOC_Current_Reset(&c);
  FOC_Current_Update(&c,0,0,0,10,0,24,0,0);   /* we=0: uq=kp*10+... nho -> chua sat */
  FOC_Current_Init(&c,0.05f,30e-6f,0.000875f,9424.778f,1e-5f); FOC_Current_Reset(&c);
  FOC_Current_Update(&c,0,0,0,10,20000,24,0,0); TRUE_("sat do ff (eq>0)",c.v_saturated); NEAR("eq>0 + tran => DONG BANG iq_int",c.iq_int,0.0,1e-9);
  FOC_Current_Init(&c,0.05f,30e-6f,0.000875f,9424.778f,1e-5f); FOC_Current_Reset(&c);
  FOC_Current_Update(&c,0,0,0,-1,20000,24,0,0); TRUE_("sat do ff (eq<0)",c.v_saturated); NEAR("eq<0 + tran => NHAN iq_int",c.iq_int,-0.0047124,1e-6);
  /* ---- khoi 5: Park nguoc ---- */
  struct {float ud,uq,th,ua,ub;} Q[]={{10,0,0,10,0},{10,0,30,8.660254f,5},{0,10,0,0,10},{0,10,90,-10,0},{10,0,90,0,10}};
  for(unsigned i=0;i<5;i++){ mk(&c); c.id_int=Q[i].ud; c.iq_int=Q[i].uq; FOC_Current_Update(&c,0,0,0,0,0,60,0,(float)(Q[i].th*D2R)); NEAR("ipark ua",c.u_alpha,Q[i].ua,2e-4); NEAR("ipark ub",c.u_beta,Q[i].ub,2e-4);}
  /* ---- khoi 6: chot trang thai ---- */
  mk(&c); c.id_int=5; c.iq_int=7; FOC_Current_Update(&c,1,2,0,0,0,24,0.4f,0.5f);
  NEAR("|u_dq|=|u_ab|",hypot(c.ud,c.uq),hypot(c.u_alpha,c.u_beta),1e-4); TRUE_("|u|<=v_max",hypot(c.u_alpha,c.u_beta)<=c.v_max+1e-4);
  { mk(&c); c.id_int=3; FOC_Current_t b=c; FOC_Current_Update(&c,1,2,0,0,0,NAN,0.1f,0.1f); b.input_fault=true; TRUE_("vbus=NaN: struct nguyen ven",memcmp(&b,&c,sizeof c)==0); }
  { mk(&c); c.id_int=3e38f; c.iq_int=3e38f; FOC_Current_t b=c; FOC_Current_Update(&c,0,0,0,0,0,24,0,0); b.input_fault=true; TRUE_("tran u_sq: struct nguyen ven + fault",memcmp(&b,&c,sizeof c)==0); }
  /* ---- lo hong da biet ---- */
  mk(&c); FOC_Current_Update(&c,1,1,0,0,0,24,1.0e30f,1.0e30f); printf("  [thong tin] theta=1e30: input_fault=%d (mong doi 1)\n",(int)c.input_fault);
  mk(&c); FOC_Current_Update(&c,1,1,0,0,1.0e30f,24,0,0);       printf("  [thong tin] we=1e30  : input_fault=%d (mong doi 1)\n",(int)c.input_fault);
  mk(&c); FOC_Current_Update(&c,1,1,0,0,0,1.0e-30f,0,0);       printf("  [thong tin] vbus=1e-30: input_fault=%d\n",(int)c.input_fault);
  printf("KET QUA: %d dung, %d sai\n",ok_n,bad_n); return bad_n!=0;
}
