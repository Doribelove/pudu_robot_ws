#include <opencv2/opencv.hpp>
#include <vector>
#include <iostream>
#include <fstream>
#include <random>
#include <set>
#include <iomanip>
#include <algorithm>
using namespace cv;
using namespace std;
using P=Point2d;
constexpr int W=2251,H=7124;
constexpr double scale=20, theta=-.017;
const Size dim(W,H);
mt19937 engine(621992);
double uniform(double a=0,double b=1){return uniform_real_distribution<double>(a,b)(engine);}
P grid(double x,double y){
  return P((x-56)*cos(theta)-(y-158)*sin(theta)+56,(x-56)*sin(theta)+(y-158)*cos(theta)+158)*scale;
}
P grid(P v){return grid(v.x,v.y);}
Mat solid(dim,CV_8U,Scalar(0)), lanes(dim,CV_8U,Scalar(0)), jun(dim,CV_8U,Scalar(0)), parked(dim,CV_8U,Scalar(0));
vector<Point> pixels(vector<P> a){vector<Point> v;for(auto p:a)v.push_back(grid(p));return v;}
void fill(Mat &b,vector<P> v,int value=255){fillPoly(b,vector<vector<Point>>{pixels(v)},Scalar(value));}
vector<P> box(double x,double y,double x2,double y2){return {{x,y},{x2,y},{x2,y2},{x,y2}};}
void wall(vector<P> v,double w=.23){polylines(solid,pixels(v),false,Scalar(1),round(w*scale));}
void core(double x,double y,double X,double Y,int side=1){
  double m=(y+Y)*.5,a=uniform(.5,1.55);
  double f=fmod(y*.731,1.);
  if(f<.33)m-=1.9;
  if(f>.66)m+=2.;
  vector<P> shape={{x+.55,y},{X-.55,y},{X,y+.58},{X,m-1.8},{X-a,m-1.8},{X-a,m+.7},{X,m+.7},{X,Y-.6},{X-.6,Y},{x,Y},{x,m+3.4},{x+.8,m+3.4},{x+.8,m+1.3},{x,m+1.3},{x,y+.55}};
  if(f<.35) shape={{x,y},{X,y},{X,Y},{x+2.4,Y},{x+2.4,Y-2},{x,Y-2},{x,y+2},{x+.7,y+2},{x+.7,y+.7},{x,y+.7}};
  else if(f<.63)shape={{x,y},{X-2.4,y},{X-2.4,y+1.3},{X,y+1.3},{X,Y},{x,Y},{x,m+.91},{x+4,m+.91},{x+4,m-.88},{x,m-.88}};
  else if(f>.81)shape=box(x,y,X,Y);
  if(side<0)for(auto& p:shape)p.x=x+X-p.x;
  fill(solid,shape,1);
}
struct Aisle {P a,b;double w;};
vector<Aisle> roads={
 {{14,46},{14,138},5.7},{{31,18},{31,155},6.25},{{48,18},{48,99},5.65},
 {{65,18},{65,146},6.4},{{82,46},{82,99},5.9},
 {{31,18},{65,18},5.5},{{14,46},{82,46},6.1},
 {{14,78},{31,78},5.2},{{48,99},{99,99},5.65},{{14,138},{65,138},6.0},
 {{31,155},{46,178},5.9},{{46,178},{46,287},6.35},
 {{65,146},{80,168},6.1},{{80,168},{80,341},6.45},
 {{29,228},{29,287},5.5},{{63,193},{63,315},6.0},{{97,193},{97,315},5.7},
 {{46,193},{97,193},6.1},{{29,228},{80,228},5.95},{{63,259},{97,259},5.85},
 {{12,287},{63,287},5.4},{{63,315},{97,315},5.65},
 {{99,68},{99,99},5.65},{{82,68},{99,68},5.7},
 {{12,247},{12,287},5.3},{{12,247},{29,247},5.3}
};
struct Zone{string kind;vector<P> ring;};
vector<Zone> zones;
vector<P> stations;
void network(){
 for(auto r:roads){
   double d=r.w/2,len=norm(r.b-r.a);
   P tangent=(r.b-r.a)/len,normal(-tangent.y,tangent.x);
   P p=r.a-d*tangent,q=r.b+d*tangent;
   vector<P> ribbon={p-normal*d,p+normal*d,q+normal*d,q-normal*d};
   fill(lanes,ribbon);zones.push_back({"lane",ribbon});
   for(double t=.08;t<len;t+=.43){
     double w=.81*sin(t*.065+1.4)+.35*cos(t*.19)+uniform(-.03,.03);
     stations.push_back(grid(r.a+tangent*t+normal*w));
   }
 }
 for(auto v:roads)for(auto h:roads)if(v.a.x==v.b.x&&h.a.y==h.b.y){
   double x=v.a.x,y=h.a.y;
   if(x<h.a.x||x>h.b.x||y<v.a.y||y>v.b.y)continue;
   auto b=box(x-v.w/2,y-h.w/2,x+v.w/2,y+h.w/2);fill(jun,b);zones.push_back({"junction_area",b});
 }
}
int vehicleCount=0,postCount=0;
void pillar(double x,double y,double l=.86,double d=.83){
  if(parked.at<uchar>(Point(grid(x,y))))return;
  fill(solid,box(x-l/2,y-d/2,x+l/2,y+d/2),2);postCount++;
}
void vehicle(double x,double y,double angle=0){
  double a=uniform(2.03,2.46),b=uniform(.84,1.0),flip=uniform()<.5?1:-1;
  angle+=uniform(-.082,.082);
  vector<P> v;
  for(P p:vector<P>{{-a,-b*.63},{-a+.09,-b*.91},{-a+.37,-b},{a-.64,-b},{a-.20,-b*.92},{a,-b*.63},{a+.035,.05},{a,b*.61},{a-.22,b*.92},{a-.6,b},{-a+.39,b},{-a+.09,b*.92},{-a,b*.67}}){
    p.x*=flip;
    v.push_back({x+p.x*cos(angle)-p.y*sin(angle),y+p.x*sin(angle)+p.y*cos(angle)});
  }
  auto pts=pixels(v);Rect r=boundingRect(pts);if(((r+Size(6,6)-Point(3,3))&Rect(0,0,W,H))!=r+Size(6,6)-Point(3,3)||countNonZero(solid(r))||countNonZero(lanes(r+Size(6,6)-Point(3,3))))return;
  fill(solid,v,3);fill(parked,v);vehicleCount++;
}
// Each structural bay has three stalls. Blank stalls stay open to the scanner.
void band(double x,double y,double Y,double density,bool upper=false){
 for(double k=floor((y-3.8)/8.4)*8.4+3.8;k+1.82<Y;k+=8.4){
   double chance=clamp(density+uniform(-.21,.28),0.,1.);
   for(int i=0;i<3;i++){
    double c=k+i*2.64+1.56;if(c<y+1.0||c+1.1>=Y||uniform()>chance) continue;
    double u=x+uniform(-.18,.18),z=c+uniform(-.16,.16);
    if(upper)vehicle(z,u,CV_PI/2);
    else vehicle(u,z);
   }
  }
}
void shell(){
 // The two decks have different pillar rows, partial perimeter walls and ramps.
 wall({{5.4,45},{6.4,39.2},{24,39.2},{24,30},{22.5,30},{22.5,8.8},{35,8.8},{35,7.1},{51,7.1},{51,10.2},{69,10.2},{69,13.5},{74.3,13.5},{74.3,36.9},{82,36.9},{82,38.2},{91,38.2},{91,60.2},{100.7,60.2},{100.7,63.3},{106.6,63.3},{106.6,89.5},{105.7,89.5},{105.7,104.6},{74.8,104.6},{74.8,114.4},{72.8,114.4},{72.8,129.4},{73.7,129.4},{73.7,143.8},{87.8,164.7},{87.8,184.2},{100.9,184.2},{100.9,186},{106.1,186},{106.1,219.2},{105,219.2},{105,242},{107.6,242},{107.6,277},{105.7,277},{105.7,313.9},{104.9,316.1},{99.8,322.4},{87.4,322.4},{87.4,329.3},{84.2,329.3},{84.2,343}});
 wall({{75.7,343},{75.7,329},{72.3,329},{72.3,324},{54.4,324},{54.4,310.6},{55.7,310.6},{55.7,295},{23.4,295},{22.4,292.5},{8.6,292.5},{6.4,290.2},{6.4,273.8}});
 wall({{5.6,263.4},{5.6,243.3},{10.3,240.5},{20.8,240.5},{20.8,234},{19.4,234},{19.4,219},{37.5,219},{37.5,203.3},{36.8,203.3},{36.8,180},{22.7,157.9},{22.7,147},{5.3,147},{5.3,128.4},{6.6,128.4},{6.6,117.2}});
 wall({{6.1,102},{6.1,96},{5,96},{5,76},{6.1,76},{6.1,70},{4.8,70},{4.8,56}});
 // Fire separation & approaches to the ramp.
 wall({{54.5,142.1},{54.5,149.2},{72.5,175.6},{72.5,184.6},{55.4,184.6},{55.4,174.7},{39.6,150},{39.6,142.1},{54.5,142.1}});
 wall({{25.75,155.5},{41.26,179.1},{41.26,181.4}});
 wall({{36.4,153.7},{51.3,176.6},{51.3,181}});
 wall({{59.5,147.6},{75.3,170.2},{75.3,176.2}});wall({{70.5,145},{85.0,166.6},{85.0,174.3}});
 wall({{42.85,103.3},{43.1,126},{43.9,126},{43.9,134},{53.8,134},{53.8,105.3},{53.5,103.3},{42.85,103.3}});
 wall({{38.5,291.5},{38.5,304},{31,304},{31,295}});
 for(auto r:vector<vector<double>>{
    {34.9,24.9,44,36.5},{52.7,28.6,60.7,41.1},{18.2,51,25.6,64.8},{18.3,95.8,26.6,111.7},
    {36,83,44.3,101.4},{51.8,55,60.5,68.8},{69,79.1,78.2,93.9},
    {19.1,116.3,26.9,130.1},{51.2,106.2,58.5,124.7},
    {49.85,201.6,58.4,218.7},{67,239,76.2,252.5},{84,198.8,92.8,218.5},
    {33.3,240.3,42,263.4},{50.3,268.4,59,281.9},{67.8,280.4,75.7,304.3},
    {83.9,263.8,92.4,280.3},{83.9,295.4,92.4,309.2}})
   core(r[0],r[1],r[2],r[3],r[1]>170?-1:1);
 wall({{15.9,267.4},{19.1,267.4},{19.1,270.1},{25.4,270.1}});
 wall({{85.9,86.5},{94.3,86.5},{94.3,87.3}});
 wall({{20.8,240.5},{20.8,243.1},{24,243.1}});
 wall({{88.8,79.6},{88.8,82.4},{92,82.4},{92,79.6},{88.8,79.6}});
 wall({{86.4,108.7},{91.5,108.7},{91.5,106.9}});
 wall({{56.7,178},{59,178},{59,182},{63.1,182}});
 wall({{20.4,158.9},{21.3,161.4},{20.6,162.3}});
 wall({{71.2,198.8},{75.9,198.8},{75.9,201.3}});
 for(auto r:vector<vector<double>>{{22.45,64.5,73.3},{22.55,82.7,96},{39.6,48.7+1.7,68},{56.5,70,93},{73.5,50.8,76},{90.6,72.2,87.1},{20.6,259,281.4},{36.8,105.8,124},{37.5,264,282.8},{54.55,231.9,246},{71.5,197.4,213.2},{71.5,263.2,267.8},{88.6,220.5,237.2},{88.6,280,295}})
    wall({{r[0],r[1]},{r[0],r[2]}},.16);
 for(auto m:vector<P>{{22.4,89.4},{56.55,81.2},{39.5,78.1},{73.55,70.8},{54.5,241},{54.45,267.1},{71.3,275.2},{88.4,234.8},{88.5,287.2}})
   wall({{m.x-4,m.y},{m.x+3.6,m.y}},.15);
 // Slits and open entrances give the range sensor partial views outside the main deck.
 for(auto p:vector<P>{{24,36.1},{22.5,23.8},{31,9},{54,10.2},{74.3,29.5},{91,47},{106.6,68},{106.6,80},{105.7,98},{73,125.2},{73.7,139},{87.8,179},{106.1,192},{105.1,226.7},{105,231},{107,256},{106,290},{103,319},{97,322},{77.4,324},{54.4,316},{28,295},{6.4,279.5},{19.4,227.6},{37,211},{37,192},{23.2,153},{5.3,136.7},{5,84.4},{5,66},{5,59.6},{55.6,184.5},{42.9,116},{54.3,121.3}})
  fill(solid,box(p.x-1.61,p.y-1.36,p.x+1.61,p.y+1.36),0);
}
void details(){
 for(auto r:roads)if(r.a.x!=r.b.x&&r.a.y!=r.b.y){
   auto t=(r.b-r.a)/norm(r.b-r.a);P n(-t.y,t.x);
   for(double k:{3.,10.5,18.,25.})for(int s:{-1,1}){
     P p=r.a+t*k+s*3.76*n;
     auto rect=Rect(Point(grid(p))-Point(11,11),Size(23,23));
     if(!countNonZero(lanes(rect))){
        fill(solid,{p-.44*t-.33*n,p+.44*t-.33*n,p+.44*t+.33*n,p-.44*t+.33*n},2);
        ++postCount;
     }
   }
 }
 for(auto r:roads){
   if(r.a.x!=r.b.x&&r.a.y!=r.b.y)continue;
   bool v=r.a.x==r.b.x;
   double start=v?r.a.y:r.a.x,end=v?r.b.y:r.b.x;
   for(double k=3.8+8.4*ceil((start-6.3)/8.4);k<end+2.5;k+=8.4)for(int s:{1,-1}){
     double x=v?r.a.x+s*4.17:k,y=v?k:r.a.y+s*4.17;
     Point b=grid(x,y);Rect roi(b.x-13,b.y-13,27,27);
     if((roi&Rect(0,0,W,H))!=roi||countNonZero(lanes(roi))||countNonZero(solid(roi)))continue;
     pillar(x,y,uniform(.68,1.),uniform(.68,1.05));
   }
 }
 for(auto v:vector<vector<double>>{
    {14,46,138,.59,.65},{31,18,138,.45,.55},{48,18,99,.55,.35},{65,18,138,.71,.58},{82,46,99,.70,.41},
    {29,228,287,.63,.64},{46,182,287,.74,.57},{63,193,315,.57,.72},{80,172,322,.47,.72},{97,193,315,.72,.6},{12,247,287,.4,.58},{99,68,99,.61,.52}})
    for(int s:{-1,1})band(v[0]+s*5.84,v[1]-2,v[2]+2,v[s<0?3:4]);
 for(auto v:vector<vector<double>>{{12.1,29,68,.45},{40.1,14,26,.26},{40.1,69,85,.48},{132.1,34,61,.55},{143.85,12,27,.5},
   {187.2,50,77,.61},{187.2,83,99,.3},{222.2,26,42,.48},{293.0,28,57,.34},{320.8,60,96,.47}})
    band(v[0],v[1],v[2],v[3],true);
}
Mat scan(){
 Mat seen(dim,CV_16U,Scalar(0)),hits(dim,CV_16U,Scalar(0));
 // Cast rays in pixel space, stop at first opaque surface. Unknown behind surfaces.
 for(auto pos:stations){
   int nr=775;
   double phase=uniform(0,2*CV_PI/nr);
   if(solid.at<uchar>(Point(pos))!=0)throw runtime_error("scanner in obstacle");
   for(int i=0;i<nr;i++){
     double a=phase+i*2*CV_PI/nr+uniform(-.00065,.00065);
     double dx=cos(a),dy=sin(a),x=pos.x,y=pos.y;
     double m=max(abs(dx),abs(dy));dx/=m;dy/=m;
     int end=uniform(8.9,13.2)*scale*m;
     if(uniform()<.127)end=uniform(17.5,21.8)*scale*m;
     bool glass=uniform()<.0051;
     for(int k=0;k<end;++k,x+=dx,y+=dy){
       int X=cvRound(x),Y=cvRound(y);
       if(unsigned(X)>=W||unsigned(Y)>=H)break;
       int id=Y*W+X;
       if(solid.data[id]){
         if(solid.data[id]==3&&glass&&sin(X*.012+Y*.021)<.3) {
          seen.ptr<ushort>()[id]++;
          continue;
         }
         if(uniform()<.98) hits.ptr<ushort>()[id]++;
         break;
       }
       seen.ptr<ushort>()[id]++;
     }
   }
 }
 Mat b(dim,CV_8U,Scalar(128));
 for(int i=0;i<W*H;i++){
   int v=seen.ptr<ushort>()[i],h=hits.ptr<ushort>()[i];
   if(v)b.data[i]=v<2&&uniform()<.56?202:255;
   if(solid.data[i]&&v)b.data[i]=202;
   if(h)b.data[i]=h<2?77:(h<6?33:1);
 }
 Mat d1,d2;
 dilate(hits,d1,getStructuringElement(MORPH_CROSS,Size(3,3)));
 dilate(hits,d2,getStructuringElement(MORPH_ELLIPSE,Size(5,5)));
 for(int i=0;i<W*H;i++)if(d2.ptr<ushort>()[i]>0){
    if(d1.ptr<ushort>()[i]>0&&b.data[i]>100)b.data[i]=uniform()<.545?33:190;
    else if(b.data[i]==255&&uniform()<.41)b.data[i]=uniform()<.61?202:77;
 }
 return b;
}
void view(string name,Mat im,int width){
 Mat sideways,out; rotate(im,sideways,ROTATE_90_COUNTERCLOCKWISE);
 resize(sideways,out,Size(width,cvRound(1.*width*W/H)),0,0,INTER_AREA);
 imwrite(name+".png",out,{IMWRITE_PNG_COMPRESSION,9});
 for(auto c:vector<pair<string,Rect>>{{"park",{4250,680,1170,578}},{"scan",{2720,430,1220,1450}}}){
   Mat item=sideways(c.second); imwrite(name+"-"+c.first+".png",item,{IMWRITE_PNG_COMPRESSION,9});
 }
}
void stats(Mat im){
 int fg=countNonZero(im>205),oc=countNonZero(im<90);
 cout<<"free "<<fg*.0025<<" square m, "<<(fg*100./im.total())<<"%, occupied "<<oc*100./im.total()<<"%, unknown "<<(im.total()-fg-oc)*100./im.total()<<"%"<<endl;
 for(int y=0;y<H;y+=400){auto a=im.rowRange(y,min(y+400,H));cout<<y/20<<":"<<int(countNonZero(a>205)*100./a.total())<<" ";}
 cout<<endl;
}
int main(int argc,char** argv){
 network();shell();::details();
 cout<<"cars "<<vehicleCount<<" pillars "<<postCount<<" intersections "<<zones.size()-roads.size()<<" scans "<<stations.size()<<endl;
 cout<<"static on lane "<<countNonZero(solid&lanes)<<endl;
 vector<Point> overlap;findNonZero(solid&lanes,overlap);
 if(!overlap.empty()){cout<<boundingRect(overlap)<<endl;for(int i=0;i<int(overlap.size());i+=130)cout<<overlap[i]<<" ";cout<<endl;}
 if(!overlap.empty()){for(auto p:overlap){if(p.x%20==0&&p.y%20==0)cerr<<p<<" ";}cerr<<endl;}
 if(argc>1){
  auto r=imread(argv[1],0);CV_Assert(r.size()==dim);stats(r);view("ref",r,1590);
 }
 auto b=scan();stats(b);view("preview",b,1590);
 Mat dist; distanceTransform(b>205,dist,DIST_L2,DIST_MASK_PRECISE);
 Mat open=dist>=12.0;floodFill(open,Point(grid(46,200)),Scalar(96));
 float minimum=1e4;int failed=0;
 for(auto r:roads)for(double u=0;u<=1;u+=.00025){
    Point p=grid(r.a+u*(r.b-r.a));
    minimum=min(minimum,dist.at<float>(p));failed+=open.at<uchar>(p)!=96;
 }
 cout<<"unconnected samples (0.60 m clearance) "<<failed<<" min centerline distance "<<minimum/20<<"m\n";
 cout<<"lane nonfree "<<countNonZero((b<=205)&lanes)<<endl;
 CV_Assert(!failed&&countNonZero((b>205)&(solid>0))==0);
 vector<Point> conflict;findNonZero((b<=205)&lanes,conflict);
 for(int i=0;i<int(conflict.size());i+=18)cout<<conflict[i]<<" ";cout<<endl;
 Mat rot;rotate(b,rot,ROTATE_90_COUNTERCLOCKWISE);imwrite("detail.png",rot(Rect(3900,420,1290,1060)));
 imwrite("garage_3w_b.pgm",b);imwrite("garage_3w_b.png",b,{IMWRITE_PNG_COMPRESSION,9});
 imwrite("aisles.pgm",lanes);imwrite("aisles.png",lanes,{IMWRITE_PNG_COMPRESSION,9});
 FileStorage fs("geometry.json",FileStorage::WRITE);
 fs<<"zones"<<"[";for(auto z:zones){fs<<"{"<<"type"<<z.kind<<"points"<<"[";for(auto p:z.ring){P t=grid(p);fs<<t;}fs<<"]"<<"}";}fs<<"]";
}
