#include "../airport/algorithms/test_towing.hpp"
#include "mppi.hpp"
#include <cassert>
#include <iostream>
using namespace regression;
int main() {
  testTowing();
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
  // A near-straight trajectory can satisfy a loose endpoint tolerance.
  // Require measurable lateral motion and heading in both turning directions.
  for (double sign : {-1., 1.}) {
    MPPI turn(c);
    Pose state{};
    Control previous{};
    std::vector<Pose> path;
    for (int j=0; j<=30; ++j) {
      const double t=j/30.;
      path.push_back({1.5*t, sign*0.12*t*t, sign*0.16*t});
    }
    for (int i=0;i<65 && distance(state,path.back())>0.10;++i) {
      auto u=turn.solve(state,previous,path,0.45,free);
      state.x+=u.speed*c.dt*std::cos(state.yaw);
      state.y+=u.speed*c.dt*std::sin(state.yaw);
      state.yaw+=turn.rate(u)*c.dt;
      previous=u;
    }
    std::cout << "bend: " << state.x << ", " << state.y << ", " << state.yaw << "\n";
    assert(distance(state,path.back())<=0.1 && sign*state.y>0.06 && sign*state.yaw>0.08);
  }
  c.temperature=0;
  try { MPPI invalid(c); assert(false); } catch (const std::invalid_argument&) {}
}
