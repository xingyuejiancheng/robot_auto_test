#include "mppi.hpp"
#include <cassert>
#include <iostream>
using namespace regression;
int main() {
  Config c;
  MPPI m(c), mirror(c);
  Pose p{0,0,0};
  Control last{};
  auto free=[](double,double){return 0.;};
  for (int i=0;i<45;++i) {
    std::vector<Pose> path;
    for(int j=0;j<=20;++j) path.push_back({j*0.05,0,0});
    auto u=m.solve(p,last,path,0.4,free);
    auto same=mirror.solve(p,last,path,0.4,free);
    assert(same.speed==u.speed && same.steering==u.steering);
    assert(u.speed<=0.400001 && u.speed>=0);
    assert(std::abs(u.speed-last.speed)<=0.080001);
    assert(std::abs(u.steering-last.steering)<=0.030001);
    p.x+=u.speed*0.1*std::cos(p.yaw);
    p.y+=u.speed*0.1*std::sin(p.yaw);
    p.yaw+=m.rate(u)*0.1;
    last=u;
    if (distance(p,path.back())<0.1) break;
  }
  std::cout<<"1m approach: "<<p.x<<", "<<p.y<<"\n";
  assert(distance(p,{1,0,0})<0.1);
  try {
    m.solve(p,last,{{2,0,0}},0.4,[](double,double){return INFINITY;});
    assert(false);
  } catch (const std::runtime_error&) {}
  c.temperature=0;
  try { MPPI invalid(c); assert(false); } catch (const std::invalid_argument&) {}
}
