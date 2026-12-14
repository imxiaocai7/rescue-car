#include <algorithm>
#include <cmath>
#include <vector>
extern "C" void fit_segment(int n,const double*x,const double*y,double*out){
 double a=0,b=0;
 std::vector<double> errors(n),tmp(n);
 double threshold=1e20;
 for(int pass=0;pass<3;pass++){
  double sx=0,sy=0,xx=0,xy=0,count=0;
  for(int i=0;i<n;i++) if(errors[i]<=threshold){
   sx+=x[i];sy+=y[i];xx+=x[i]*x[i];xy+=x[i]*y[i];count++;
  }
  if(count>=10){
   a=(count*xy-sx*sy)/(count*xx-sx*sx);
   b=(sy-a*sx)/count;
  }
  for(int i=0;i<n;i++)errors[i]=std::abs(y[i]-(a*x[i]+b));
  if(pass<2){
   tmp=errors;
   auto mid=tmp.begin()+n/2;
   std::nth_element(tmp.begin(),mid,tmp.end());
   double median=n%2?*mid:(*mid+*std::max_element(tmp.begin(),mid))/2;
   threshold=std::max(2.,2.5*median);
  }
 }
 out[0]=a;out[1]=b;out[2]=0;
 for(auto e:errors)out[2]+=std::min(e,10.);
}
