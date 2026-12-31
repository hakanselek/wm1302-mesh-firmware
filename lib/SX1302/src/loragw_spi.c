/* ESP32 transport; the SX1302 burst address is a FIFO window, not auto-incremented between chunks. */
#include <string.h>
#include "loragw_spi.h"
#include "wm1302_platform.h"
static int target;
int lgw_spi_open(const char *path, void **out) {
 if (!path || !out || strcmp(path,"wm1302") || wm_platform_begin()) return -1;
 *out=&target; return 0;
}
int lgw_spi_close(void *t) { return t==&target?0:-1; }
static int burst(void *t,uint8_t mux,uint16_t a,const uint8_t *tx,uint8_t *rx,uint16_t n) {
 if(t!=&target || !n || (!tx&&!rx)) return -1;
 uint8_t h[4]={mux,(uint8_t)((a>>8)&0x7f),(uint8_t)a,0};
 if(tx)h[1]|=0x80;
 for(unsigned off=0;off<n;) {
  unsigned k=n-off; if(k>1024)k=1024;
  if(wm_transfer(h,tx?3:4,tx?tx+off:NULL,rx?rx+off:NULL,k))return -1;
  off+=k;
 }
 return 0;
}
int lgw_spi_wb(void*t,uint8_t m,uint16_t a,const uint8_t*d,uint16_t n){return burst(t,m,a,d,NULL,n);}
int lgw_spi_rb(void*t,uint8_t m,uint16_t a,uint8_t*d,uint16_t n){return burst(t,m,a,NULL,d,n);}
int lgw_spi_w(void*t,uint8_t m,uint16_t a,uint8_t d){return lgw_spi_wb(t,m,a,&d,1);}
int lgw_spi_r(void*t,uint8_t m,uint16_t a,uint8_t*d){return lgw_spi_rb(t,m,a,d,1);}
int lgw_spi_rmw(void*t,uint8_t m,uint16_t a,uint8_t o,uint8_t l,uint8_t d){
 uint8_t old; if(!l||l>8||o+l>8||lgw_spi_r(t,m,a,&old))return -1;
 uint8_t mask=((1u<<l)-1)<<o;
 return lgw_spi_w(t,m,a,(old&~mask)|((d<<o)&mask));
}
uint16_t lgw_spi_chunk_size(void){return 1024;}
