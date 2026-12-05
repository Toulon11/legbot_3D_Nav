// Real sensor-to-return DDA, same half-open voxels/ties as interval_rays.hpp.
// This is a bounded per-frame workspace, never an accumulated planning map.
extern "C" __global__ void trace_free_voxels(
    const float *points, const long long count,
    const double sx, const double sy, const double sz,
    const double resolution, const double ox, const double oy, const double oz,
    const double max_range, const int lx, const int ly, const int lz,
    const int nx, const int ny, const int nz, unsigned int *free_voxels, int *error) {
  const long long id=(long long)blockIdx.x*blockDim.x+threadIdx.x;
  if(id>=count)return;
  const double origin[3]={sx,sy,sz};
  const double offset[3]={ox-resolution*.5,oy-resolution*.5,oz};
  double delta[3],direction[3],crossing[3],dt[3];
  int cell[3],hit[3],step[3];
  for(int i=0;i<3;++i) {
    const double value=points[3*id+i];
    if(!isfinite(value) || fabs((value-offset[i])/resolution)>=2147483645.)return;
    delta[i]=value-origin[i];
  }
  const double length=hypot(delta[0],hypot(delta[1],delta[2]));
  const double numerical_margin=1e-12*fmax(1.,max_range);
  if(fabs(length-1e-9)<numerical_margin)atomicOr(error,2);
  if(length<=1e-9)return;
  const double reach=fmin(length,max_range);
  for(int i=0;i<3;++i) {
    direction[i]=delta[i]/length;
    cell[i]=(int)floor((origin[i]-offset[i])/resolution);
    hit[i]=(int)floor(((double)points[3*id+i]-offset[i])/resolution);
    step[i]=direction[i]>0?1:direction[i]<0?-1:0;
    dt[i]=step[i]?resolution/fabs(direction[i]):__longlong_as_double(0x7ff0000000000000LL);
    crossing[i]=step[i]?(offset[i]+(cell[i]+(step[i]>0))*resolution-origin[i])/direction[i]:dt[i];
  }
  double distance=0.;
  while(distance<reach-1e-9 && (cell[0]!=hit[0] || cell[1]!=hit[1] || cell[2]!=hit[2])) {
    const double next=fmin(crossing[0],fmin(crossing[1],crossing[2]));
    // Libm implementations may round the final bits differently. Delegate a
    // near-threshold ray frame to canonical CPU evidence, not an uncertain bit.
    if(fabs(reach-1e-9-distance)<numerical_margin ||
       fabs(fmin(next,reach)-distance-1e-9)<numerical_margin)atomicOr(error,2);
    if(fmin(next,reach)-distance>1e-9) {
      const long long x=(long long)cell[0]-lx,y=(long long)cell[1]-ly,z=(long long)cell[2]-lz;
      if(x<0 || x>=nx || y<0 || y>=ny || z<0 || z>=nz) {atomicOr(error,1);return;}
      atomicOr(free_voxels+(x*ny+y)*nz+z,1u);
    }
    for(int i=0;i<3;++i) {
      if(fabs(crossing[i]-next-1e-10)<numerical_margin)atomicOr(error,2);
      if(crossing[i]<=next+1e-10) {cell[i]+=step[i];crossing[i]+=dt[i];}
    }
    distance=next;
  }
}
