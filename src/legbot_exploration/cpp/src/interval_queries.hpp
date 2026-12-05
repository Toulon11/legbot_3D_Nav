// Batched reads of committed physical intervals. Geometry is owned by Python;
// this index retains sparse buffers and receives only changed column metadata.
// The scalar Python implementation remains the semantic reference.
using QueryKey = std::array<int, 3>;
struct IntervalQueries {
  struct Passage { double ground, upper; int layer; };
  struct Column {
    std::vector<Passage> passages;
    std::vector<double> supports;
    std::vector<std::pair<double,double>> obstacles;
  };
  struct Buffer { py::array owner; char *data; py::ssize_t sx, sy; };
  std::map<QueryKey,Buffer> buffers;
  std::map<XY,Column> columns;
  std::map<XY,Keys> obstacle_tiles;
  std::array<int,field_count> offsets{};
  std::set<int> layers;
  std::vector<std::tuple<int,int,double,bool>> footprint;
  Keys disk;
  int reach=0;
  int size;
  double origin, spacing, tolerance, step, share, minimum;
  bool layout=false;
  IntervalQueries(int b, double z0, double dh, double tol, double max_step, double open_share,
                  std::vector<std::tuple<int,int,double,bool>> disk,double min_clearance)
    : footprint(std::move(disk)),size(b),origin(z0),spacing(dh),tolerance(tol),step(max_step),share(open_share),minimum(min_clearance) {
    for(auto [dx,dy,w,in_disk]:footprint)if(in_disk){
      this->disk.emplace(dx,dy);reach=std::max({reach,std::abs(dx),std::abs(dy)});
    }
  }
  double number(char *p, Field f) const {
    double v;std::memcpy(&v,p+offsets[f],sizeof(v));return v;
  }
  bool bit(char *p, Field f) const {return p && *(reinterpret_cast<unsigned char*>(p+offsets[f]));}
  std::int64_t identity(char *p) const {
    std::int64_t v;std::memcpy(&v,p+offsets[F_g_surface_id],sizeof(v));return v;
  }
  char *cell(int k, int x, int y) const {
    const int bx=Grid::div(x,size),by=Grid::div(y,size);
    auto it=buffers.find({k,bx,by});if(it==buffers.end())return nullptr;
    return it->second.data+(x-bx*size)*it->second.sx+(y-by*size)*it->second.sy;
  }
  void update(const Keys &changed, py::dict passages, py::dict supports, py::dict walls,
              py::dict blocks, const std::set<int> &current_layers) {
    layers=current_layers;
    for(const auto &xy:changed){
      const auto key=py::make_tuple(xy.first,xy.second);Column c;
      const XY tile{Grid::div(xy.first,size),Grid::div(xy.second,size)};
      auto old=columns.find(xy);
      if(old!=columns.end()&&!old->second.obstacles.empty()){
        auto found=obstacle_tiles.find(tile);
        if(found!=obstacle_tiles.end()){found->second.erase(xy);if(found->second.empty())obstacle_tiles.erase(found);}
      }
      if(passages.contains(key))for(auto item:passages[key]){
        const auto row=py::cast<std::tuple<double,int,double>>(item);
        const int k=std::get<1>(row);
        const QueryKey tile{k,Grid::div(xy.first,size),Grid::div(xy.second,size)};
        const auto bk=py::make_tuple(tile[0],tile[1],tile[2]);
        if(blocks.contains(bk)){
          auto a=py::cast<py::array>(blocks[bk]);
          if(!layout){py::dict one;one[py::cast(XY{0,0})]=a;Grid g(one,size);offsets=g.offsets;layout=true;}
          // Own the array while a native reader may hold its address.
          buffers.insert_or_assign(tile,Buffer{a,static_cast<char*>(a.mutable_data()),a.strides(0),a.strides(1)});
        }
        c.passages.push_back({std::get<0>(row),std::get<2>(row),k});
      }
      if(supports.contains(key))for(auto item:supports[key])c.supports.push_back(py::cast<py::tuple>(item)[0].cast<double>());
      if(walls.contains(key))c.obstacles=walls[key].cast<std::vector<std::pair<double,double>>>();
      if(!c.obstacles.empty())obstacle_tiles[tile].insert(xy);
      if(c.passages.empty() && c.obstacles.empty() && c.supports.empty())columns.erase(xy);
      else columns.insert_or_assign(xy,std::move(c));
    }
  }
  const Column *column(int x,int y) const {
    auto it=columns.find({x,y});return it==columns.end()?nullptr:&it->second;
  }
  const std::pair<double,double> *obstacle(int x,int y,double z) const {
    if(obstacle_tiles.empty())return nullptr;
    auto c=column(x,y);if(!c)return nullptr;
    auto at=std::upper_bound(c->obstacles.begin(),c->obstacles.end(),
        std::make_pair(z+1e-7,std::numeric_limits<double>::infinity()));
    if(at==c->obstacles.begin())return nullptr;--at;
    return at->first-1e-7<=z && z<=at->second+1e-7?&*at:nullptr;
  }
  const std::pair<double,double> *body_obstacle(int x,int y,double ground) const {
    const auto *c=column(x,y);if(!c||!std::isfinite(ground))return nullptr;
    const double low=ground+std::max(step,tolerance),high=ground+minimum;
    auto at=std::lower_bound(c->obstacles.begin(),c->obstacles.end(),std::make_pair(high-1e-7,-std::numeric_limits<double>::infinity()));
    if(at==c->obstacles.begin())return nullptr;--at;
    return at->second>low+1e-7?&*at:nullptr;
  }
  struct Row {char *p=nullptr;bool blocked=false;explicit operator bool() const{return p||blocked;}};
  double value(Row r,Field f) const {
    if(!r.p){
      if(f==F_passage_cost||f==F_terrain_cost||f==F_inflated_terrain_cost)return 50.;
      return std::numeric_limits<double>::quiet_NaN();
    }
    double v=number(r.p,f);
    if(f==F_C && bit(r.p,F_interval_node) && std::isnan(v))v=number(r.p,F_C_clear);
    if(r.blocked && (f==F_passage_cost||f==F_terrain_cost||f==F_inflated_terrain_cost))v=std::max(50.,v);
    return v;
  }
  bool flag(Row r,Field f) const {
    if(r.blocked && (f==F_solid||f==F_solid_hard||f==F_hard))return true;
    return bit(r.p,f);
  }
  Row observed(int k,int x,int y) const {
    const double z=origin+k*spacing;
    const bool blocked=obstacle(x,y,z)!=nullptr;
    Row row{cell(k,x,y),false};
    if(row.p){
      const double g=value(row,F_G),u=value(row,F_C);
      if(!flag(row,F_unknown)&&std::isfinite(g)&&!std::isnan(u)&&u>g&&z>g+1e-7&&
          (std::isfinite(u)?z<u-1e-7:z<=g+share+1e-7))return {row.p,body_obstacle(x,y,g)!=nullptr};
    }
    return {nullptr,blocked};
  }
  Row observed(int x,int y,double z) const {
    return observed(static_cast<int>(std::floor((z-origin)/spacing+1e-7)),x,y);
  }
  using Record=std::tuple<int,double,double,std::int64_t>;
  std::vector<std::pair<XY,std::vector<Record>>> directory(const Keys &keys) {
    std::vector<std::pair<XY,std::vector<Record>>> result;result.reserve(keys.size());
    py::gil_scoped_release release;
    for(auto xy:keys){
      std::vector<Record> records;auto found=columns.find(xy);
      if(found!=columns.end()){
        auto &c=found->second;c.supports.clear();
        for(const auto &entry:c.passages){
          Row row{cell(entry.layer,xy.first,xy.second),false};
          if(!row.p)continue;
          if(bit(row.p,F_interval_node)&&std::isnan(number(row.p,F_C))&&
              !std::isfinite(number(row.p,F_C_clear)))continue;
          const double g=value(row,F_G),u=value(row,F_C),cut=origin+entry.layer*spacing;
          if(flag(row,F_unknown)||!std::isfinite(g)||std::isnan(u)||u<=g||cut<=g+1e-7||
              (std::isfinite(u)?!(cut<u-1e-7):!(cut<=g+share+1e-7)))continue;
          records.emplace_back(entry.layer,g,u,identity(row.p));c.supports.push_back(g);
        }
      }
      result.emplace_back(xy,std::move(records));
    }
    return result;
  }
  int owner(double ground) const {return static_cast<int>(std::floor((ground-origin+1e-7)/spacing))+1;}
  Row step_support(int k,int x,int y,double reference) const {
    const auto c=column(x,y);Row best;double distance=step+1e-7;
    if(!c||!std::isfinite(reference))return {};
    for(const auto &p:c->passages){
      if(p.layer==k)continue;
      const auto row=observed(p.layer,x,y);const double cost=value(row,F_terrain_cost);
      const double gap=std::abs(value(row,F_G)-reference);
      if(row.p&&!flag(row,F_solid)&&!flag(row,F_unknown)&&gap<=distance){
        best=row;distance=gap;
      }
    }
    return best;
  }
  double comparison_height(int x,int y,double reference) const {
    const auto *c=column(x,y);if(!c)return NAN;
    double result=NAN,distance=2*step+tolerance+1e-7;
    for(const auto &p:c->passages){
      const double gap=std::abs(p.ground-reference);
      if(p.upper-std::max(p.ground,reference)+1e-7>=minimum&&gap<=distance){result=p.ground;distance=gap;}
    }
    return result;
  }
  Row tread(int k,int x,int y,double reference) const {
    const auto blocked=body_obstacle(x,y,reference);
    if(!blocked)return {};
    const auto upper=step_support(k,x,y,reference);
    return upper&&value(upper,F_G)>=blocked->second-1e-7?upper:Row{};
  }
  Row support(int k,int x,int y,double reference) const {
    const auto row=observed(k,x,y);
    if(row&&!flag(row,F_solid)&&(!std::isfinite(reference)||std::abs(value(row,F_G)-reference)<=step+1e-7))return row;
    const auto upper=step_support(k,x,y,reference);return upper?upper:row;
  }
  std::pair<double,std::string> state(int k,int x,int y) const {
    const auto row=observed(k,x,y);
    if(!row||flag(row,F_unknown))return {50.,"missing_support"};
    const double ground=value(row,F_G),terrain=value(row,F_terrain_cost);
    if(flag(row,F_solid))return {50.,(row.blocked||body_obstacle(x,y,ground))?"known_obstacle":"insufficient_clearance"};
    if(terrain<0)return {50.,"unassessed"};
    if(terrain>20)return {terrain,"terrain_limit"};
    double cost=terrain;
    for(const auto &[dx,dy,weight,in_disk]:footprint){
      const auto hit=body_obstacle(x+dx,y+dy,ground);
      if(hit){if(in_disk)return {50.,"known_obstacle_footprint"};cost=std::max(cost,50.*weight);}
      if(!in_disk)continue;
      const auto near=support(k,x+dx,y+dy,ground);
      if(!near||flag(near,F_unknown)||!std::isfinite(value(near,F_G))){
        const double measured=comparison_height(x+dx,y+dy,ground);
        return {50.,std::isfinite(measured)&&std::abs(measured-ground)>step+1e-7?"terrain_limit":"missing_footprint"};
      }
      if(std::abs(value(near,F_G)-ground)>step+1e-7)return {50.,"terrain_limit"};
      if(flag(near,F_solid)||value(near,F_C)+1e-7<ground+minimum)return {50.,"insufficient_clearance"};
      const double other=value(near,F_terrain_cost);
      if(other<0)return {50.,"unassessed"};
      if(other>20)return {other,"terrain_limit"};
    }
    return {cost,cost<=20?"ready":"known_obstacle_footprint"};
  }
  std::vector<std::tuple<QueryKey,double,std::string>> states(const std::vector<QueryKey> &keys) const {
    std::vector<std::tuple<QueryKey,double,std::string>> result;result.reserve(keys.size());
    py::gil_scoped_release release;
    for(auto key:keys){auto s=state(key[0],key[1],key[2]);result.emplace_back(key,s.first,s.second);}
    return result;
  }
  py::object traversable_mask(int k,int bx,int by,py::array actual,py::object floor) const {
    const auto found=buffers.find({k,bx,by});
    // A query must refer to the committed buffer registered in this index.
    if(found==buffers.end()||found->second.owner.ptr()!=actual.ptr())return py::none();
    bool filtered=!floor.is_none();double height=0.,band=0.;
    if(filtered){const auto range=floor.cast<std::pair<double,double>>();height=range.first;band=range.second;}
    py::array_t<bool> result({size,size});auto out=result.mutable_unchecked<2>();
    const double cut=origin+k*spacing;
    {
      py::gil_scoped_release release;
      for(int x=0;x<size;++x)for(int y=0;y<size;++y){
        const int cx=bx*size+x,cy=by*size+y;char *p=cell(k,cx,cy);
        Row row{p,false};const double ground=value(row,F_G),upper=value(row,F_C);
        const bool eligible=bit(p,F_measured)&&!bit(p,F_unknown)&&!bit(p,F_solid)&&
            std::isfinite(ground)&&!std::isnan(upper)&&ground+1e-7<cut&&cut<upper-1e-7&&
            value(row,F_inflated_terrain_cost)>=0.&&
            (!filtered||std::abs(ground-height)<=band+1e-7);
        bool ready=eligible&&state(k,cx,cy).first<=20.;
        out(x,y)=ready;
      }
    }
    return result;
  }
  using Summary=std::tuple<XY,bool,bool,double,std::int64_t,double,bool,int,std::string>;
  std::vector<Summary> summaries(const Keys &keys,double height) const {
    std::vector<Summary> result;result.reserve(keys.size());
    py::gil_scoped_release release;
    for(auto [x,y]:keys){
      const auto row=observed(x,y,height);const double ground=value(row,F_G),terrain=value(row,F_terrain_cost);
      // Unknowns share one immutable Python summary. Do not marshal a
      // nine-field object per empty column when Z leaves a large room.
      if(!row)continue;
      const bool source=row&&!flag(row,F_solid)&&0<=terrain&&terrain<=20;
      int k=0;std::pair<double,std::string> s{-1.,""};
      if(source){k=owner(ground);s=state(k,x,y);}
      result.emplace_back(XY{x,y},bool(row),source,ground,row.p?identity(row.p):0,s.first,
          bool(row)&&flag(row,F_solid),k,s.second);
    }
    return result;
  }
};
