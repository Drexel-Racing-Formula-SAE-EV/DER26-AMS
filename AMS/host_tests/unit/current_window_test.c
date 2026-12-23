#include <assert.h>
#include <stdio.h>
#include "logic/cells/ams_measurement.h"
static void sample(ams_current_window_accumulator_t *a, unsigned t, int valid) {
 ams_current_window_set_sensor_metadata(a,500,1);
 ams_current_window_update(a,t,2.0f,2.0f,valid,true,1);
}
int main(void) {
 ams_current_window_accumulator_t can,scan;
 ams_current_window_t w,v;
 ams_current_window_init(&can,0); ams_current_window_init(&scan,0);
 for(unsigned t=0;t<2000;t+=20){
  sample(&can,t,1); sample(&scan,t,1);
  if(t%100==60) assert(ams_current_window_rotate(&scan,t+1,&v));
  if(t%100==80){
    assert(ams_current_window_rotate(&can,t+19,&w));
    assert(w.valid && w.latest_sample_tick==t && w.sample_count==5);
    assert(w.calibration_id==1 && w.calibration_record_confident && w.uncertainty_mA==500);
    assert(w.sequence==t/100+1);
  }
 }
 sample(&can,2000,0); sample(&can,2020,1);
 assert(!ams_current_window_rotate(&can,2025,&w));
 sample(&can,2040,1);
 assert(!ams_current_window_rotate(&can,2141,&w));
 puts("PASS independent windows, calibration, sequence, invalid and stale samples");
}
void vPortEnterCritical(void){}
void vPortExitCritical(void){}
uint8_t accumulator_configured_smb_count(const accumulator_t *dev){(void)dev;return 0;}
