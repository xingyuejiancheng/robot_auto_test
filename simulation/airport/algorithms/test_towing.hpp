#pragma once
#include "towing.hpp"
#include <cassert>

inline void testTowing() {
  using namespace regression;
  const std::vector<Part> parts{{false,1.46,4.9,2.8},{false,-1.64,2.12,2.8},
    {true,-13.7,10.6,35.6},{true,-29,8.8,14}};
  std::vector<Box> obstacles;
  const Pose origin{0,0,0};
  Towing tow{0,obstacles,parts,1.64,13.6,.5585};
  auto loaded=tow;
  loaded.dt=.2;
  loaded.speed=1.;
  assert(loaded.step(origin,{.22,0,0})>0 && std::abs(loaded.peak_kn-25)<1e-8);
  assert(!std::isfinite(loaded.step(origin,{.30,0,0})));
  auto derated=tow;
  derated.dt=.2; derated.speed=1.;
  derated.warn_kn=10.; derated.stop_kn=20.;
  assert(!std::isfinite(derated.step(origin,{.22,0,0})));
  auto curved=tow;
  assert(curved.step(origin,{.3,0,.025})>0);
  assert(std::abs(curved.yaw+1.64*.025/13.6)<1.e-8);
  assert(tow.yaw==0);
  auto jackknife=tow;
  jackknife.yaw=-.54;
  assert(!std::isfinite(jackknife.step(origin,{.1,0,.06})));
  assert(tow.step(origin,origin)==0.);
  obstacles.push_back({-15,19,.4,.4});
  assert(tow.step(origin,origin)>0);
  obstacles[0].y=17.;
  assert(!std::isfinite(tow.step(origin,origin)));
  MPPI solver(Config{});
  try {
    solver.solve(origin,{},{{2,0,0}},.45,[](double,double){return 0.;},tow);
    assert(false);
  } catch(const std::runtime_error&) {}
  obstacles.clear();
  const auto u=solver.solve(origin,{},{{2,0,0}},.45,[](double,double){return 0.;},tow);
  assert(u.speed>0);
}
