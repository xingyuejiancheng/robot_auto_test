#pragma once
#include "../../controller/mppi.hpp"

namespace regression {
struct Box { double x, y, length, width; };
struct Part { bool aircraft; double offset,length,width; };

// A copy lives inside each sampled trajectory. The input boxes and footprint
// remain immutable during the solve. The rear axle is the reference point.
struct Towing {
  double yaw;
  const std::vector<Box>& obstacles;
  const std::vector<Part>& parts;
  double offset, main_gear, max_angle;

  // Speed and mass in m/s and tonnes. A non-positive dt selects geometry-only planning.
  double speed=0., dt=0., tonnes=50., margin=.25, peak_kn=0.;
  double warn_kn=36., stop_kn=72.;

  double step(Pose from, Pose tug) {
    const double ds=distance(from,tug);
    const double turn=angle(tug.yaw-from.yaw);
    const double beta=angle(from.yaw-yaw);
    const double dyaw=(ds*std::sin(beta)-offset*turn*std::cos(beta))/main_gear;
    double load_cost=0.;
    if(dt>0.) {
      // Main-gear no-slip approximation: longitudinal inertia and lateral
      // acceleration from the changing aircraft heading, resolved in the body frame.
      const double next=ds/dt;
      const double kn=tonnes*std::hypot((next-speed)/dt, next*dyaw/dt);
      if (!std::isfinite(kn) || kn>=stop_kn) return INFINITY;
      peak_kn=std::max(peak_kn,kn);
      load_cost=.035*std::pow(kn/warn_kn,2)+.8*std::pow(std::max(0.,kn-warn_kn)/warn_kn,2);
      speed=next;
    }
    yaw+=dyaw;
    const double articulation=std::abs(angle(tug.yaw-yaw));
    if (!std::isfinite(articulation) || articulation>=max_angle) return INFINITY;
    const double tc=std::cos(tug.yaw), ts=std::sin(tug.yaw);
    const double ac=std::cos(yaw), as=std::sin(yaw);
    double nearest=100;
    for(const auto& part:parts) {
      const bool jet=part.aircraft;
      const double c=jet?ac:tc, s=jet?as:ts;
      const double x=tug.x-(jet?offset*tc:0)+part.offset*c;
      const double y=tug.y-(jet?offset*ts:0)+part.offset*s;
      const double l=part.length, w=part.width;
      // Cover intervening motion with an upper bound on corner travel.
      const double sweep=ds+offset*std::abs(turn)+
        (std::abs(part.offset)+.5*std::hypot(l,w))*std::abs(jet?dyaw:turn);
      for(const auto &o:obstacles) {
        const double dx=o.x-x,dy=o.y-y;
        const double gap=std::max({
          std::abs(dx)-.5*(l*std::abs(c)+w*std::abs(s)+o.length),
          std::abs(dy)-.5*(l*std::abs(s)+w*std::abs(c)+o.width),
          std::abs(c*dx+s*dy)-.5*(l+o.length*std::abs(c)+o.width*std::abs(s)),
          std::abs(c*dy-s*dx)-.5*(w+o.length*std::abs(s)+o.width*std::abs(c))});
        if (gap<=margin+sweep) return INFINITY;
        nearest=std::min(nearest,gap);
      }
    }
    const double tight=std::max(0.,1.8-nearest);
    const double hinge=articulation/max_angle;
    return load_cost + .55*hinge*hinge*hinge*hinge + 3.*dyaw*dyaw + .65*tight*tight;
  }
};
}  // namespace regression
