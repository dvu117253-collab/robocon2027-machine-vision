// Optional offline regression using the installed Jazzy Karto SDK and synthetic scans.
#include <karto_sdk/Karto.h>
#include <iostream>
#include <limits>
#include <memory>
using namespace karto;
void stats(const char* name, const RangeReadingsVector& r, const Name& sensor, unsigned passes) {
  LocalizedRangeScan scan(sensor,r);
  scan.SetCorrectedPose(Pose2(0,0,0));
  LocalizedRangeScanVector scans{&scan};
  std::unique_ptr<OccupancyGrid> g(OccupancyGrid::CreateFromScans(scans,.05,passes,.1));
  int free=0, occ=0, unknown=0;
  for (int y=0;y<g->GetHeight();++y) for(int x=0;x<g->GetWidth();++x){
    auto v=*g->GetDataPointer(Vector2<kt_int32s>(x,y));
    if(v==GridStates_Free) ++free; else if(v==GridStates_Occupied) ++occ; else ++unknown;
  }
  std::cout<<name<<": "<<g->GetWidth()<<"x"<<g->GetHeight()<<" free="<<free<<" occupied="<<occ<<" unknown="<<unknown<<"\n";
  if (std::string(name)=="all_no_returns" && (occ!=0 || free<1000)) std::exit(2);
  if (std::string(name)=="conditioned" && (occ==0 || free<1000)) std::exit(3);
}
int main(){
  Name sensor("test_laser");
  std::unique_ptr<LaserRangeFinder> l(LaserRangeFinder::CreateLaserRangeFinder(LaserRangeFinder_Custom,sensor));
  l->SetMinimumRange(.1); l->SetMaximumRange(12.); l->SetRangeThreshold(8.);
  l->SetMinimumAngle(-M_PI); l->SetMaximumAngle(M_PI);
  l->SetAngularResolution(2*M_PI/719);
  SensorManager::GetInstance()->RegisterSensor(l.get());
  RangeReadingsVector raw(l->GetNumberOfRangeReadings(),std::numeric_limits<double>::infinity());
  for(size_t i=370;i<450;i++) raw[i]=3.0;
  auto capped=raw;
  for(auto &x:capped) if(std::isinf(x)&&x>0) x=8.;
  stats("original",raw,sensor,2);
  stats("conditioned",capped,sensor,0);
  stats("all_no_returns",RangeReadingsVector(raw.size(),8.),sensor,0);
  SensorManager::GetInstance()->UnregisterSensor(l.get());
}
