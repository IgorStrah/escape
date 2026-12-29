#include <float.h>
// t[n][c], a[m][c] doubles; per-channel open-end DTW, returns sum over channels of min D[n][j], j in [jlo,jhi] / n
double dtw_sum(const double*t,int n,const double*a,int m,int nc,const double*W,int band,int jlo,int jhi){
  static double prev[1024],cur[1024]; double tot=0;
  for(int k=0;k<nc;k++){
    if(W[k]==0) continue;
    for(int j=0;j<=m;j++) prev[j]=DBL_MAX; prev[0]=0;
    for(int i=1;i<=n;i++){
      for(int j=0;j<=m;j++) cur[j]=DBL_MAX;
      int lo,hi; if(band>0){lo=i-band<1?1:i-band; hi=i+band>m?m:i+band;} else {lo=(i+1)/2; if(lo<1)lo=1; hi=2*i>m?m:2*i;}
      for(int j=lo;j<=hi;j++){
        double d=t[(i-1)*nc+k]-a[(j-1)*nc+k]; if(d<0)d=-d; d*=W[k];
        double b=prev[j-1]; if(prev[j]<b)b=prev[j]; if(cur[j-1]<b)b=cur[j-1];
        cur[j]= b==DBL_MAX?DBL_MAX:b+d;
      }
      for(int j=0;j<=m;j++) prev[j]=cur[j];
    }
    int lo=jlo<1?1:jlo; if(lo>m)lo=m; int hi=jhi>m?m:jhi; double best=DBL_MAX;
    for(int j=lo;j<=hi;j++) if(prev[j]<best)best=prev[j];
    tot+=best/n;
  }
  return tot;
}
