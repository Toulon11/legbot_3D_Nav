// Commit only downloaded derived fields. Measured boundaries, identities and
// evidence are never copied back from the device.
py::dict commit_cost_batch(py::dict blocks,int size,const std::vector<XY> &tiles,
    py::array_t<double,py::array::c_style> values,
    py::array_t<std::int32_t,py::array::c_style> flags,const Keys &base_tiles,double minimum) {
  Grid g(blocks,size);
  constexpr std::array<Field,16> fields{F_q,F_m,F_gx,F_gy,F_feature_valid,F_flat,
      F_passage_cost,F_relief_cost,F_terrain_cost,F_inflated_terrain_cost,
      F_terrain_inflation_reference,F_solid,F_unknown,F_hard,F_solid_hard,F_unknown_hard};
  if(values.ndim()!=4||flags.ndim()!=4||values.shape(0)!=16||flags.shape(0)!=4||
     values.shape(1)!=static_cast<py::ssize_t>(tiles.size())||flags.shape(1)!=values.shape(1)||
     values.shape(2)!=size||values.shape(3)!=size||flags.shape(2)!=size||flags.shape(3)!=size)
    throw std::invalid_argument("invalid CUDA cost commit buffers");
  auto v=values.unchecked<4>();auto f=flags.unchecked<4>();Keys changed;
  std::map<XY,std::array<int,6>> counts;std::array<std::int64_t,3> work{};
  {
    py::gil_scoped_release release;
    for(size_t i=0;i<tiles.size();++i){
      const auto tile=tiles[i];bool touched=base_tiles.count(tile);std::array<int,6> c{};
      for(int x=0;x<size;++x)for(int y=0;y<size;++y){
        char *p=g.at(tile.first*size+x,tile.second*size+y);
        if(!p)throw std::invalid_argument("missing CUDA commit block");
        for(size_t j=0;j<fields.size();++j){
          const auto field=fields[j];const double value=v(j,i,x,y);
          if(field==F_feature_valid||field==F_flat||field==F_solid||field==F_unknown||
             field==F_hard||field==F_solid_hard||field==F_unknown_hard)g.flag(p,field)=value!=0.;
          else g.f(p,field)=value;
        }
        if(f(0,i,x,y)){changed.emplace(tile.first*size+x,tile.second*size+y);touched=true;}
        for(int j=0;j<3;++j)work[j]+=f(j+1,i,x,y);
        const bool finite=std::isfinite(g.f(p,F_G));
        c[0]+=finite;c[1]+=g.flag(p,F_solid);c[2]+=finite&&g.flag(p,F_hard);
        const double cost=g.f(p,F_inflated_terrain_cost);
        c[3]+=finite&&!g.flag(p,F_unknown)&&!g.flag(p,F_solid)&&!g.flag(p,F_hard)&&cost>=0&&cost<=20;
        c[4]+=finite&&!g.flag(p,F_feature_valid);
        c[5]+=finite&&double(g.f(p,F_C))-double(g.f(p,F_G))<minimum;
      }
      if(touched)counts[tile]=c;
    }
  }
  py::dict result,block_counts;
  constexpr std::array names{"measured_surface_cells","solid_cells","unknown_inflated_cells",
                            "safe_cells","unassessed_gradient_cells","low_clearance_cells"};
  for(auto &[tile,c]:counts){py::dict entry;for(size_t j=0;j<c.size();++j)entry[names[j]]=c[j];
    block_counts[py::cast(tile)]=std::move(entry);}
  result["changed"]=changed;result["counts"]=std::move(block_counts);result["totals"]=work;
  return result;
}
