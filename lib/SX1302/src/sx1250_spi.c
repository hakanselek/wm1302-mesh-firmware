#include "sx1250_spi.h"
#include "loragw_aux.h"
#include "wm1302_platform.h"
int sx1250_spi_w(void*t,uint8_t m,sx1250_op_code_t op,uint8_t*d,uint16_t n){
 if(!t||!d||n>256||(m!=1&&m!=2))return -1;
 wait_ms(1); uint8_t h[2]={m,(uint8_t)op}; return wm_transfer(h,2,d,0,n);
}
int sx1250_spi_r(void*t,uint8_t m,sx1250_op_code_t op,uint8_t*d,uint16_t n){
 if(!t||!d||n>256||(m!=1&&m!=2))return -1;
 wait_ms(1); uint8_t h[2]={m,(uint8_t)op}; return wm_transfer(h,2,d,d,n);
}
