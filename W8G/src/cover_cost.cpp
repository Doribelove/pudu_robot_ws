#include "cover_cost.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <nlohmann/json.hpp>

namespace cover {
namespace {
using json=nlohmann::json;
constexpr double inf=std::numeric_limits<double>::infinity();
constexpr double pi=3.14159265358979323846;
double sq(double v){ return v*v; }
double nonnegative(double v){ return std::max(0.,v); }
double angle(double v){ return std::remainder(v,2*pi); }
Point rotate_add(Point p,double ct,double st,double x,double y){
    return {p.x+ct*x-st*y,p.y+st*x+ct*y};
}
void require(bool b,const std::string& msg){if(!b)throw std::runtime_error(msg);}
double dist_box2(Point p,const Box& b){
    return sq(std::max({b.x0-p.x,0.,p.x-b.x1}))+sq(std::max({b.y0-p.y,0.,p.y-b.y1}));
}
int build_index(BranchIndex& idx,int begin,int end){
    Box b{inf,-inf,inf,-inf};
    auto& seg=idx.segments;
    for(int i=begin;i<end;++i){
        auto q=seg[i].box;
        b={std::min(b.x0,q.x0),std::max(b.x1,q.x1),std::min(b.y0,q.y0),std::max(b.y1,q.y1)};
    }
    int id=idx.tree.size();
    idx.tree.push_back({b,begin,end,-1,-1});
    if(end-begin<=5)return id;
    int mid=(end+begin)/2;bool splitx=b.x1-b.x0>b.y1-b.y0;
    std::nth_element(seg.begin()+begin,seg.begin()+mid,seg.begin()+end,[splitx](const auto& a,const auto& c){
        return splitx ? a.box.x0+a.box.x1<c.box.x0+c.box.x1 : a.box.y0+a.box.y1<c.box.y0+c.box.y1;
    });
    int left=build_index(idx,begin,mid),right=build_index(idx,mid,end);
    idx.tree[id].left=left;idx.tree[id].right=right;
    return id;
}
struct BrushMatch { double squared=inf,fraction=0.; Point target; size_t segment=0; };
void nearest(const BranchIndex& idx,int id,Point p,BrushMatch& hit){
    const auto& t=idx.tree[id];
    if(dist_box2(p,t.box)>=hit.squared)return;
    if(t.left==-1){
        for(int i=t.begin;i<t.end;++i){
            const auto& seg=idx.segments[i];
            double dx=seg.q.x-seg.p.x,dy=seg.q.y-seg.p.y,den=dx*dx+dy*dy;
            double f=den==0 ? 0 : std::clamp(((p.x-seg.p.x)*dx+(p.y-seg.p.y)*dy)/den,0.,1.);
            Point q{seg.p.x+f*dx,seg.p.y+f*dy};double d=sq(p.x-q.x)+sq(p.y-q.y);
            if(d<hit.squared)hit={d,f,q,seg.original};
        }
        return;
    }
    int a=t.left,b=t.right;
    if(dist_box2(p,idx.tree[a].box)>dist_box2(p,idx.tree[b].box))std::swap(a,b);
    nearest(idx,a,p,hit);nearest(idx,b,p,hit);
}

struct Match { Ref ref; double f=0,df=0,l=0; };
Match match(const Scene& scene,Point p,double s){
    const auto& v=scene.ref;
    auto it=std::upper_bound(v.begin(),v.end(),s,[](double a,const Ref& b){return a<b.s;});
    auto j=std::clamp<std::ptrdiff_t>(it-v.begin()-1,0,v.size()-2);
    const auto& a=v[j];const auto& b=v[j+1];double ds=b.s-a.s;
    double u=std::clamp((s-a.s)/ds,0.,1.);double turn=angle(b.theta-a.theta);
    Ref r{s,a.x+u*(b.x-a.x),a.y+u*(b.y-a.y),a.theta+u*turn,
        a.lower+u*(b.lower-a.lower),a.upper+u*(b.upper-a.upper),a.side,a.branch};
    if(u==1.){r.side=b.side;r.branch=b.branch;}
    double c=std::cos(r.theta),sn=std::sin(r.theta);
    double dx=p.x-r.x,dy=p.y-r.y,l=-dx*sn+dy*c;
    return {r,dx*c+dy*sn,(-(b.x-a.x)*c-(b.y-a.y)*sn+l*turn)/ds,l};
}
template<typename V>void read_grid(const std::filesystem::path& path,int rows,int cols,bool top,std::vector<V>& v){
    const size_t n=static_cast<size_t>(rows)*cols;
    require(std::filesystem::file_size(path)==n*sizeof(V),"grid size mismatch: "+path.string());
    std::ifstream f(path,std::ios::binary);v.resize(n);
    f.read(reinterpret_cast<char*>(v.data()),sizeof(V)*n);require(bool(f),"grid read failure");
    if(top){
        for(int y=0;y<rows/2;++y)
            std::swap_ranges(v.begin()+static_cast<size_t>(y)*cols,v.begin()+static_cast<size_t>(y+1)*cols,
                             v.begin()+static_cast<size_t>(rows-1-y)*cols);
    }
}
}

void prepare(Scene& sc){
    auto& g=sc.field;
    require(g.rows>1 && g.cols>1 && g.resolution>0 && std::isfinite(g.resolution) &&
        g.esdf.size()==size_t(g.rows)*g.cols && g.occupancy.size()==g.esdf.size(),"invalid scene grid or occupancy");
    require(sc.stations.size()>=2 && sc.anchors.size()==sc.stations.size() && sc.seed_kappa.size()==sc.stations.size(),"node arrays disagree");
    require(sc.ref.size()>=2 && !sc.branches.empty() && !sc.circles.empty(),"missing reference, brush branch, or body");
    for(size_t i=0;i<sc.stations.size();++i)
        require(std::isfinite(sc.stations[i]) && std::isfinite(sc.anchors[i]) && std::isfinite(sc.seed_kappa[i]) &&
                (!i || sc.stations[i]>sc.stations[i-1]),"invalid stations or seed");
    for(size_t i=0;i<sc.ref.size();++i){
        auto r=sc.ref[i];
        require(std::isfinite(r.s)&&std::isfinite(r.x)&&std::isfinite(r.y)&&std::isfinite(r.theta)&&
                std::isfinite(r.lower)&&std::isfinite(r.upper)&&r.lower<=r.upper&&
                (!i || r.s>sc.ref[i-1].s) && (r.side==1 || r.side==-1) &&
                r.branch>=0&&r.branch<int(sc.branches.size()),"invalid reference fields");
    }
    for(auto c:sc.circles)require(std::isfinite(c.x)&&std::isfinite(c.y)&&std::isfinite(c.r)&&c.r>0,"invalid body circle");
    for(float d:g.esdf)require(std::isfinite(d),"non-finite ESDF");
    sc.index.clear();
    for(const auto& curve:sc.branches){
        require(curve.size()>=2,"brush target requires two points");
        BranchIndex idx;
        for(size_t j=1;j<curve.size();++j){
            auto p=curve[j-1],q=curve[j];
            require(std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(q.x)&&std::isfinite(q.y),"invalid brush target");
            idx.segments.push_back({p,q,{std::min(p.x,q.x),std::max(p.x,q.x),std::min(p.y,q.y),std::max(p.y,q.y)},j-1});
        }
        build_index(idx,0,idx.segments.size());sc.index.push_back(std::move(idx));
    }
    g.row_runs.assign(g.rows,{});
    for(int y=0;y<g.rows;++y){
        int x=0;
        while(x<g.cols){
            while(x<g.cols&&!g.occupancy[size_t(y)*g.cols+x])++x;
            int begin=x;
            while(x<g.cols&&g.occupancy[size_t(y)*g.cols+x])++x;
            if(x>begin)g.row_runs[y].emplace_back(begin,x);
        }
    }
}

Scene load_scene(const std::filesystem::path& source){
    std::ifstream f(source);require(bool(f),"missing scene "+source.string());json j;f>>j;
    Scene sc;const auto& st=j.at("start");sc.start={st.at(0),st.at(1),st.at(2),st.size()>3 && !st[3].is_null()?st[3].get<double>():0.,0.};
    sc.stations=j.at("stations").get<std::vector<double>>();sc.anchors=j.at("anchors").get<std::vector<double>>();sc.seed_kappa=j.at("seed_kappa").get<std::vector<double>>();
    for(auto& r:j.at("ref"))sc.ref.push_back({r.at(0),r.at(1),r.at(2),r.at(3),r.at(4),r.at(5),r.at(6),r.at(7)});
    for(auto& br:j.at("branches")){
        std::vector<Point> v;
        for(auto& p:br)v.push_back({p.at(0),p.at(1)});
        sc.branches.push_back(std::move(v));
    }
    for(auto& c:j.at("circles"))sc.circles.push_back({c.at(0),c.at(1),c.at(2)});
    sc.brush_forward=j.value("brush_forward",.267);sc.brush_lateral=j.value("brush_lateral",.20);sc.kappa_max=j.value("kappa_max",1/.35);
    auto& g=sc.field;const auto& md=j.at("grid");
    g.rows=md.at("rows");g.cols=md.at("cols");g.resolution=md.at("resolution");
    g.origin_x=md.at("origin_x");g.origin_y=md.at("origin_y");
    require(g.rows>1&&g.cols>1&&g.resolution>0,"invalid grid metadata");
    const auto order=md.at("row_order").get<std::string>();require(order=="top_down"||order=="bottom_up","unknown row order");
    read_grid(source.parent_path()/md.at("file").get<std::string>(),g.rows,g.cols,order=="top_down",g.esdf);
    read_grid(source.parent_path()/md.at("occupancy_file").get<std::string>(),g.rows,g.cols,order=="top_down",g.occupancy);
    prepare(sc);return sc;
}

Projection project(const Scene& scene,Point p,double anchor){
    const double lo=std::clamp(anchor-.35,scene.ref.front().s,scene.ref.back().s);
    const double hi=std::clamp(anchor+.35,scene.ref.front().s,scene.ref.back().s);
    double s=std::clamp(anchor,lo,hi);
    auto result=[](const Match& a){return Projection{a.ref.s,a.l,std::abs(a.f),a.ref,a.f};};
    for(int i=0;i<8;++i){
        const auto a=match(scene,p,s);if(std::abs(a.f)<1e-8)return result(a);
        if(std::abs(a.df)<1e-12)break;
        double next=std::clamp(s-a.f/a.df,lo,hi);
        if(std::abs(s-next)<1e-11)break;
        s=next;
    }
    Match previous=match(scene,p,lo),best=previous;
    Match root;double nearest_anchor=inf;
    auto scan=[&](double next){
        Match b=match(scene,p,next);
        if(std::abs(b.f)<std::abs(best.f))best=b;
        if(previous.f*b.f<0 || std::abs(previous.f)<1e-7 || std::abs(b.f)<1e-7){
            Match m=std::abs(b.f)<std::abs(previous.f)?b:previous;
            if(std::abs(m.f)>=1e-7){
                double l=previous.ref.s,r=next; bool first_negative=previous.f<0;
                for(int i=0;i<24;++i){m=match(scene,p,.5*(l+r));if((m.f<0)==first_negative)l=m.ref.s;else r=m.ref.s;}
            }
            if(std::abs(m.ref.s-anchor)<nearest_anchor){nearest_anchor=std::abs(m.ref.s-anchor);root=m;}
        }
        previous=b;
    };
    auto it=std::upper_bound(scene.ref.begin(),scene.ref.end(),lo,[](double s,const Ref& r){return s<r.s;});
    for(;it!=scene.ref.end()&&it->s<hi;++it)scan(it->s);
    scan(hi);
    return result(std::isfinite(nearest_anchor)?root:best);
}

double distance_field(const Grid& g,Point p,bool* inside){
    double mx=(p.x-g.origin_x)/g.resolution,my=(p.y-g.origin_y)/g.resolution;
    bool in=mx>=0&&my>=0&&mx<g.cols&&my<g.rows;
    if(inside)*inside=in;
    double u=std::clamp(mx-.5,0.,double(g.cols-1)),v=std::clamp(my-.5,0.,double(g.rows-1));
    int x=std::min(int(u),g.cols-2),y=std::min(int(v),g.rows-2);
    double fx=u-x,fy=v-y;
    auto at=[&](int x,int y){return double(g.esdf[size_t(y)*g.cols+x]);};
    double low=at(x,y)*(1-fx)+at(x+1,y)*fx, high=at(x,y+1)*(1-fx)+at(x+1,y+1)*fx;
    if(!in) return std::min({0.,mx*g.resolution,my*g.resolution,(g.cols-mx)*g.resolution,(g.rows-my)*g.resolution});
    return low*(1-fy)+high*fy;
}

Evaluation evaluate(const Scene& sc,const Path& path,std::vector<Detail>* details,std::vector<double>* circle_gaps){
    Evaluation e;
    if(details)details->clear();
    if(circle_gaps)circle_gaps->clear();
    const size_t n=path.size();
    auto invalid=[&](){e.total=inf;e.task=inf;e.geometry_valid=false;e.node_safe=false;return e;};
    if(n<2||n!=sc.anchors.size())return invalid();
    const double L=path.back().s-path.front().s;if(!(L>0)||!std::isfinite(L))return invalid();
    // A fixed starting pose is shared by all compared parameterizations.
    if(std::hypot(path[0].x-sc.start.x,path[0].y-sc.start.y)>1e-5 ||
       std::abs(angle(path[0].theta-sc.start.theta))>1e-5)return invalid();
    if(details)details->reserve(n);
    if(circle_gaps)circle_gaps->reserve(n*sc.circles.size());
    e.min_gap=e.min_post_gap=inf;e.node_safe=true;
    double previous_station=0.;
    for(size_t i=0;i<n;++i){
        const auto& q=path[i];const double ds=i?q.s-path[i-1].s:0;
        if(!std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.theta)||!std::isfinite(q.kappa)||
           !std::isfinite(q.s)||(i&&ds<=0))return invalid();
        double w=.5*(ds+(i+1<n?path[i+1].s-q.s:0))/L;
        double c=std::cos(q.theta),s=std::sin(q.theta);Point p{q.x,q.y};
        auto a=project(sc,p,sc.anchors[i]);e.projection_residual=std::max(e.projection_residual,a.residual);
        if(i)e.order_violation=std::max({e.order_violation,previous_station-a.s,a.s-previous_station-(3*ds+.05)});
        previous_station=a.s;
        double gap=inf;
        for(auto circle:sc.circles){
            Point center=rotate_add(p,c,s,circle.x,circle.y);bool inside;
            double g=distance_field(sc.field,center,&inside)-circle.r;
            if(circle_gaps)circle_gaps->push_back(g);
            gap=std::min(gap,g);e.component[0]+=w/sc.circles.size()*sq(nonnegative(-g)/.05);
            if(i&&(!inside||g<0))e.node_safe=false;
        }
        e.min_gap=std::min(e.min_gap,gap);if(i)e.min_post_gap=std::min(e.min_post_gap,gap);
        e.kappa_peak=std::max(e.kappa_peak,std::abs(q.kappa));e.component[1]+=w*sq(nonnegative(std::abs(q.kappa)-sc.kappa_max)/.2);
        double rear=distance_field(sc.field,p);double shortfall=nonnegative(.5-rear);
        e.rear_shortfall=std::max(e.rear_shortfall,shortfall);e.component[2]+=w*sq(shortfall/.1);
        const Ref& ref=a.reference;
        Point brush=rotate_add(p,c,s,sc.brush_forward,sc.brush_lateral*ref.side);
        BrushMatch hit;nearest(sc.index[ref.branch],0,brush,hit);
        double d=std::sqrt(hit.squared);
        e.component[3]+=w*hit.squared/sq(.05);e.brush_mean+=d/n;e.brush_max=std::max(e.brush_max,d);
        const double bound=std::max({0.,ref.lower-a.lateral,a.lateral-ref.upper});
        e.component[4]+=w*sq(bound/.05);e.bound_max=std::max(bound,e.bound_max);
        if(i)e.component[5]+=ds/L*sq((q.kappa-path[i-1].kappa)/ds);
        if(details)details->push_back({q.s,a.s,a.lateral,ref.lower,ref.upper,brush,hit.target,d,gap,rear,ref.branch,a.signed_longitudinal});
    }
    e.smooth_rms=std::sqrt(e.component[5]);
    for(size_t k=0;k<6;++k)e.total+=weights[k]*e.component[k];
    e.task=e.total-weights[0]*e.component[0];
    e.geometry_valid=std::isfinite(e.total)&&e.projection_residual<=.005&&e.order_violation<=1e-5;
    return e;
}

namespace {
// Exact distance to the union of closed occupied cell squares and map exterior, capped
// at cap. A row run is a single filled rectangle in world coordinates.
double solid_distance(const Grid& g,Point p,double cap){
    if(!std::isfinite(p.x)||!std::isfinite(p.y))return -inf;
    double mx=p.x-g.origin_x,my=p.y-g.origin_y,res=g.resolution;
    double radius=std::min({cap,mx,my,g.cols*res-mx,g.rows*res-my});
    if(radius<=0)return radius;
    double best=radius*radius;
    int iy0=std::max(0,int(std::floor((my-radius)/res)));
    int iy1=std::min(g.rows-1,int(std::floor((my+radius)/res)));
    double xl=(mx-radius)/res,xh=(mx+radius)/res;
    for(int iy=iy0;iy<=iy1;++iy){
        double dy=std::max({0.,iy*res-my,my-(iy+1)*res}),dy2=dy*dy;
        if(dy2>=best)continue;
        const auto& runs=g.row_runs[iy];
        auto it=std::lower_bound(runs.begin(),runs.end(),xl,[](auto run,double x){return run.second<x;});
        for(;it!=runs.end()&&it->first<=xh;++it){
            double dx=std::max({0.,it->first*res-mx,mx-it->second*res});
            best=std::min(best,dy2+dx*dx);
            if(best==0)return 0.;
        }
    }
    return std::sqrt(best);
}

struct Pose {Point p;double theta;};
bool check_interval(const Grid& g,Circle circle,Pose a,Pose b,Sweep& out,int depth){
    const double heading_delta=angle(b.theta-a.theta);
    Pose m{{.5*(a.p.x+b.p.x),.5*(a.p.y+b.p.y)},a.theta+.5*heading_delta};
    double reach=.5*std::hypot(b.p.x-a.p.x,b.p.y-a.p.y)+
                 2*std::hypot(circle.x,circle.y)*std::sin(std::abs(heading_delta)*.25);
    auto center=rotate_add(m.p,std::cos(m.theta),std::sin(m.theta),circle.x,circle.y);
    // The distance to a closed set is 1-Lipschitz. Every centre on this SE(2)
    // segment is in a ball of radius 'reach' around the midpoint centre.
    double gap=solid_distance(g,center,circle.r+reach+.3)-circle.r;
    ++out.samples;
    if(gap>=reach){
        out.min_gap=std::min(out.min_gap,gap-reach);
        return true;
    }
    if(gap<0||depth>=14||reach<1.e-6){
        out.min_gap=std::min(out.min_gap,gap-reach);
        if(gap>=0)out.unresolved=true;
        return false;
    }
    return check_interval(g,circle,a,m,out,depth+1)&&check_interval(g,circle,m,b,out,depth+1);
}
}
double occupied_distance(const Grid& grid,Point p,double cap) { return solid_distance(grid,p,cap); }

Sweep certify(const Scene& sc,const Path& path){ return certify(sc,path,0.); }

Sweep certify(const Scene& sc,const Path& path,double extra_radius_m){
    Sweep out;out.min_gap=inf;
    if(path.size()<2 || !std::isfinite(extra_radius_m) || extra_radius_m<0.)return out;
    for(auto p:path)if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.theta))return out;
    for(size_t i=1;i<path.size();++i){
        auto& a=path[i-1];auto& b=path[i];
        for(auto c:sc.circles) {
            c.r+=extra_radius_m;
            if(!check_interval(sc.field,c,{{a.x,a.y},a.theta},{{b.x,b.y},b.theta},out,0))return out;
        }
    }
    out.safe=true;return out;
}
} // namespace cover
