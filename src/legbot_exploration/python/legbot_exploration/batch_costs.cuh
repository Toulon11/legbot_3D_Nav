// Exact stencil/deadband rules of layer_kernels.cpp, over local SoA tile batches.
// NVRTC supplies device math declarations; no host Toolkit headers are needed.
#define NAN __longlong_as_double(0x7ff8000000000000ULL)
#define INFINITY __longlong_as_double(0x7ff0000000000000ULL)
enum {G,C,CC,INTERVAL,MEASURED,Q,M,GX,GY,VALID,FLAT,PASSAGE,RELIEF,TERRAIN,
      INFLATED,REFERENCE,SOLID,UNKNOWN,HARD,SOLID_HARD,UNKNOWN_HARD,LOWER,UPPER};
struct Grid {
  double *a,*p; int *seed,*w,*adj,b,n,kh,ih;
  __device__ int at(int i,int dx,int dy) {
    int x=i%(b*b)/b+dx,y=i%b+dy,t=i/(b*b);
    int bx=x/b-(x<0&&x%b),by=y/b-(y<0&&y%b);
    if(bx<-1||bx>1||by<-1||by>1)return -1;
    int tile=adj[t*9+(bx+1)*3+by+1];
    return tile<0?-1:tile*b*b+(x-bx*b)*b+(y-by*b);
  }
  __device__ double get(int f,int i) {return i<0?NAN:a[f*n+i];}
  __device__ void put(int f,int i,double v) {a[f*n+i]=v;}
  __device__ int mark(int f,int i) {return i<0?0:w[f*n+i];}
  __device__ int s(int f,int i) {return i<0?0:seed[f*n+i];}
  __device__ bool diff(double x,double y) {return !(x==y||(isnan(x)&&isnan(y)));}
  __device__ int category(double x) {return x<0?-1:x>=50?2:x>20?1:0;}
  __device__ bool changed(double x,double y,int dead) {
    return x!=y&&(category(x)!=category(y)||fabs(x-y)>p[dead]);
  }
  __device__ double height(int i,double ref) {
    double cur=get(G,i);if(fabs(cur-ref)<=p[4]+1e-5)return cur;
    double best=cur,d=p[4]+1e-5;
    for(int f=LOWER;f<=UPPER;f++){double h=get(f,i),gap=fabs(h-ref);if(gap<=d){best=h;d=gap;}}
    return best;
  }
  __device__ void differences(int i,double z,double &dx,double &dy) {
    dx=dy=NAN;if(!isfinite(z))return;
    for(int axis=0;axis<2;axis++)for(int sign=-1;sign<=1;sign+=2){
      double h=height(at(i,axis==0?sign:0,axis==1?sign:0),z);
      if(!isfinite(h))continue;double v=(h-z)*sign;
      double &d=axis==0?dx:dy;if(!isfinite(d)||fabs(v)>fabs(d))d=v;
    }
  }
  __device__ double weight(int dx,int dy) {
    double v=1.-(hypot((double)dx,(double)dy)*p[0]-p[1])/(p[2]+p[0]);
    return v<0?0:v>1?1:v;
  }
};
#define ARGS double *a,int *seed,int *w,int *adj,double *p,int b,int tiles,int kh,int ih
#define START Grid g{a,p,seed,w,adj,b,tiles*b*b,kh,ih}; int i=blockIdx.x*blockDim.x+threadIdx.x; if(i>=g.n)return;
extern "C" __global__ void features(ARGS) {
  START
  bool updated=g.s(1,i)||g.s(2,i),yes=updated;
  for(int axis=0;axis<2;axis++)for(int sign=-1;sign<=1;sign+=2){
    int j=g.at(i,axis==0?sign:0,axis==1?sign:0);yes|=g.s(1,j)||g.s(2,j);
  }
  if(!yes)return;
  double dx,dy;g.differences(i,g.get(G,i),dx,dy);
  double q=dx*dx+dy*dy,m=dx*dx;if(dy*dy>m)m=dy*dy;
  bool valid=isfinite(dx)&&isfinite(dy);double v=1.2*p[0]*p[3],sq=v*v;
  bool flat=valid&&q<=sq;
  if(g.get(VALID,i)!=valid||g.get(FLAT,i)!=flat||g.diff(g.get(Q,i),q)||g.diff(g.get(M,i),m)){
    w[i]=w[g.n+i]=1;
  }
  if(g.get(VALID,i)!=valid||g.get(FLAT,i)!=flat)w[2*g.n+i]=1;
  g.put(VALID,i,valid);g.put(FLAT,i,flat);g.put(GX,i,dx/p[0]);g.put(GY,i,dy/p[0]);g.put(Q,i,q);g.put(M,i,m);
}
extern "C" __global__ void relief(ARGS) {
  START
  if(!g.get(MEASURED,i))return;
  bool yes=g.s(0,i)||g.mark(1,i);
  for(int dx=-kh-1;dx<=kh+1&&!yes;dx++)for(int dy=-kh-1;dy<=kh+1;dy++){
    int j=g.at(i,dx,dy);if(g.s(2,j)||(abs(dx)<=kh&&abs(dy)<=kh&&g.mark(2,j))){yes=true;break;}
  }
  if(!yes)return;w[5*g.n+i]=1;
  bool old_solid=g.get(SOLID,i),old_unknown=g.get(UNKNOWN,i),old_pending=g.get(PASSAGE,i)<0;
  double z=g.get(G,i),upper=isfinite(g.get(C,i))?g.get(C,i):g.get(INTERVAL,i)?g.get(CC,i):g.get(C,i);
  double passage=-1,relief=-1,v=1.2*p[0]*p[3],sq=v*v;
  if(isfinite(z)){
    double clearance=upper-z;
    if(isfinite(upper))passage=clearance+1e-7<p[5]?50.:(20.*(p[6]-clearance)>0?20.*(p[6]-clearance):0.);
    else if(!g.get(INTERVAL,i))passage=0.;
  }
  if(g.get(VALID,i)){
    if(g.get(FLAT,i))relief=15.*g.get(Q,i)/sq;
    else if(g.get(M,i)<=p[4]*p[4]&&p[4]>0){
      int count=0;
      for(int dx=-kh;dx<=kh;dx++)for(int dy=-kh;dy<=kh;dy++){
        int j=g.at(i,dx,dy);double h=g.height(j,z);
        if(j>=0&&h==g.get(G,j))count+=g.get(FLAT,j)&&g.get(Q,j)<sq;
        else {double x,y;g.differences(j,h,x,y);count+=x*x+y*y<sq;}
      }
      relief=count>=(int)(p[7]*((2*kh+1)*(2*kh+1)))-1?20.*g.get(M,i)/(p[4]*p[4]):50.;
    }else relief=50.;
  }else if(passage>=50)relief=0.;
  if(g.changed(g.get(RELIEF,i),relief,8)){g.put(RELIEF,i,relief);w[i]=1;}
  if(g.get(PASSAGE,i)!=passage){g.put(PASSAGE,i,passage);w[i]=1;}
  double terrain=passage>=0&&g.get(RELIEF,i)>=0?passage+g.get(RELIEF,i):-1.;
  if(g.get(TERRAIN,i)!=terrain){g.put(TERRAIN,i,terrain);w[i]=1;}
  double old=g.get(REFERENCE,i);bool boundary=false;
  if(old!=terrain&&old>=0&&terrain>=0){
    for(int dx=-ih;dx<=ih&&!boundary;dx++)for(int dy=-ih;dy<=ih;dy++){
      double current=g.get(INFLATED,g.at(i,dx,dy));if(!isfinite(current)||current<0)continue;
      double weight=g.weight(dx,dy),before=old*weight,after=terrain*weight;
      for(int k=0;k<2;k++){double b=k?50.:20.;
        if((current<=b&&b<after&&before<=b)||(current>b&&b>=after&&before>=current-1e-8)){boundary=true;break;}
      }
    }
  }
  if(g.changed(old,terrain,9)||boundary){g.put(REFERENCE,i,terrain);w[3*g.n+i]=1;}
  g.put(SOLID,i,terrain>=50);g.put(UNKNOWN,i,!isfinite(z));
  if(old_solid!=(terrain>=50)||old_unknown!=(!isfinite(z))||old_pending!=(passage<0))w[4*g.n+i]=1;
}
extern "C" __global__ void inflate(ARGS) {
  START
  if(!g.get(MEASURED,i))return;bool yes=false;
  for(int dx=-ih;dx<=ih&&!yes;dx++)for(int dy=-ih;dy<=ih;dy++)if(g.mark(3,g.at(i,dx,dy))){yes=true;break;}
  if(!yes)return;w[6*g.n+i]=1;double value=-1.;
  if(g.get(TERRAIN,i)>=0)for(int dx=-ih;dx<=ih;dx++)for(int dy=-ih;dy<=ih;dy++){
    double t=g.get(TERRAIN,g.at(i,dx,dy)),v=t*g.weight(dx,dy);
    if(t>=0&&g.weight(dx,dy)>0&&v>value)value=v;
  }
  if(g.changed(g.get(INFLATED,i),value,10)){g.put(INFLATED,i,value);w[i]=1;}
}
extern "C" __global__ void hard(ARGS) {
  START
  if(!g.get(MEASURED,i))return;
  double radius=p[1]+p[2];int half=(int)ceil(radius/p[0]+.5);bool yes=false;
  for(int dx=-half;dx<=half&&!yes;dx++)for(int dy=-half;dy<=half;dy++)if(g.mark(4,g.at(i,dx,dy))){yes=true;break;}
  if(!yes)return;w[7*g.n+i]=1;bool unknown=false,solid=false;
  for(int dx=-half;dx<=half;dx++)for(int dy=-half;dy<=half;dy++){
    double x=fabs((double)dx)*p[0]-.5*p[0],y=fabs((double)dy)*p[0]-.5*p[0];
    if(hypot(x>0?x:0,y>0?y:0)>radius+1e-8)continue;
    int j=g.at(i,dx,dy);unknown|=j<0||g.get(UNKNOWN,j)||g.get(PASSAGE,j)<0.;solid|=j>=0&&g.get(SOLID,j);
  }
  if(unknown!=g.get(UNKNOWN_HARD,i)||solid!=g.get(SOLID_HARD,i)){
    g.put(UNKNOWN_HARD,i,unknown);g.put(SOLID_HARD,i,solid);g.put(HARD,i,unknown||solid);w[i]=1;
  }
}

__device__ int ray_cell(int x,int y,double first,double last,const double *a,const double *z,
                        const int *xy,const int *offset,const double *bands,int columns,
                        int tx,int ty,double tolerance) {
  first=first>1e-7?first:1e-7;last=last<1.-1e-7?last:1.-1e-7;
  if(first>last)return false;
  int lo=0,hi=columns;
  while(lo<hi){int mid=(lo+hi)/2;
    if(xy[2*mid]<x||(xy[2*mid]==x&&xy[2*mid+1]<y))lo=mid+1;else hi=mid;}
  if(lo==columns||xy[2*lo]!=x||xy[2*lo+1]!=y)return false;
  double z0=a[2]+first*(z[2]-a[2]),z1=a[2]+last*(z[2]-a[2]);
  if(z0>z1){double temp=z0;z0=z1;z1=temp;}
  for(int k=offset[lo];k<offset[lo+1];k++)
    if(bands[2*k]<=z1&&bands[2*k+1]>=z0&&!(x==tx&&y==ty&&bands[2*k+1]<=z[2]+tolerance))return lo+1;
  return false;
}
extern "C" __global__ void occluded(const double *starts,const double *targets,int count,
    const int *xy,const int *offset,const double *bands,int columns,
    double ox,double oy,double resolution,double tolerance,int *out) {
  int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=count)return;
  const double *a=starts+3*i,*z=targets+3*i;
  double ax=(a[0]-ox)/resolution+.5,ay=(a[1]-oy)/resolution+.5;
  double bx=(z[0]-ox)/resolution+.5,by=(z[1]-oy)/resolution+.5;
  int x=(int)floor(ax),y=(int)floor(ay),tx=(int)floor(bx),ty=(int)floor(by);
  double dx=bx-ax,dy=by-ay;int sx=(dx>0)-(dx<0),sy=(dy>0)-(dy<0);
  double nx=sx?(x+(sx>0)-ax)/dx:INFINITY,ny=sy?(y+(sy>0)-ay)/dy:INFINITY;
  double stepx=sx?1./fabs(dx):INFINITY,stepy=sy?1./fabs(dy):INFINITY,first=0.;
  bool edge_x=!sx&&fabs(ax-x)<1e-9,edge_y=!sy&&fabs(ay-y)<1e-9;
  for(int loop=0;loop<4096&&first<1.-1e-9;loop++){
    double last=fmin(1.,fmin(nx,ny));
    int hit=ray_cell(x,y,first,last,a,z,xy,offset,bands,columns,tx,ty,tolerance);
    if(!hit&&edge_x)hit=ray_cell(x-1,y,first,last,a,z,xy,offset,bands,columns,tx,ty,tolerance);
    if(!hit&&edge_y)hit=ray_cell(x,y-1,first,last,a,z,xy,offset,bands,columns,tx,ty,tolerance);
    if(!hit&&edge_x&&edge_y)hit=ray_cell(x-1,y-1,first,last,a,z,xy,offset,bands,columns,tx,ty,tolerance);
    if(hit){out[i]=hit;return;}if(last>=1.-1e-9){out[i]=0;return;}
    bool crossx=nx<=last+1e-9,crossy=ny<=last+1e-9;
    if(crossx&&crossy&&last>1e-9){
      hit=ray_cell(x+sx,y,last,last,a,z,xy,offset,bands,columns,tx,ty,tolerance);
      if(!hit)hit=ray_cell(x,y+sy,last,last,a,z,xy,offset,bands,columns,tx,ty,tolerance);
      if(hit){out[i]=hit;return;}
    }
    if(crossx){x+=sx;nx+=stepx;}if(crossy){y+=sy;ny+=stepy;}first=last;
  }
  out[i]=first<1.-1e-9?-1:0;
}
