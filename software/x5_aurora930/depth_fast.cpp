#include <cmath>
#include <cstdint>
extern "C" void project_depth(int n,int w,int h,const uint16_t* raw,const double* rays,const double* t,const double* k,const double* d,float* out){
 for(int i=0;i<n;i++){
  if(!raw[i])continue;
  double s=.001*raw[i],z=rays[i*3+2]*s+t[2];
  if(z<=0)continue;
  double x=(rays[i*3]*s+t[0])/z,y=(rays[i*3+1]*s+t[1])/z;
  double r=x*x+y*y,a=1+r*(d[0]+r*(d[1]+r*d[4]));
  long u=lrint(k[0]*(x*a+2*d[2]*x*y+d[3]*(r+2*x*x))+k[2]);
  long v=lrint(k[4]*(y*a+d[2]*(r+2*y*y)+2*d[3]*x*y)+k[5]);
  if(u>=0&&u<w&&v>=0&&v<h){
   float &p=out[v*w+u];
   if(z*1000<p)p=z*1000;
  }
 }
}
