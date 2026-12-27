#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace regression {
struct Pose { double x, y, yaw; };
struct Control { double speed, steering; };
struct Config {
  int samples = 384, horizon = 20, seed = 17;
  double dt = 0.1, wheelbase = 1., max_steering = 0.4, steering_rate = 0.3;
  double max_speed = 0.45, acceleration = 0.8, speed_noise = 0.2;
  double steering_noise = 0.12, temperature = 0.35;
};

inline double angle(double a) { return std::atan2(std::sin(a), std::cos(a)); }
inline double distance(Pose p, Pose q) { return std::hypot(p.x-q.x, p.y-q.y); }

// Kinematic bicycle model. The Nav2 interface uses yaw rate, not wheel angle.
struct Solo {
  double step(Pose, Pose) { return 0.; }
};

class MPPI {
  Config cfg;
  std::mt19937 rng;
  std::normal_distribution<double> gaussian{0.,1.};
  std::vector<Control> nominal, samples;
  std::vector<double> costs;

  Pose advance(Pose p, Control u) const {
    double turn = rate(u) * cfg.dt;
    p.x += u.speed * cfg.dt * std::cos(p.yaw + turn/2);
    p.y += u.speed * cfg.dt * std::sin(p.yaw + turn/2);
    p.yaw += turn;
    return p;
  }

public:
  explicit MPPI(Config c): cfg(c), rng(c.seed) {
    if (c.horizon < 2 || c.samples < 2 || c.samples > 4096 || c.horizon > 100)
      throw std::invalid_argument("Invalid MPPI dimensions");
    for (double v: {c.dt,c.wheelbase,c.max_steering,c.steering_rate,c.max_speed,
                    c.acceleration,c.speed_noise,c.steering_noise,c.temperature})
      if (!(v>0 && std::isfinite(v))) throw std::invalid_argument("Invalid MPPI parameter");
    if (c.max_steering >= 1.57) throw std::invalid_argument("Steering exceeds bicycle model");
    samples.resize(c.samples*c.horizon);
    costs.resize(c.samples);
    reset();
  }
  void reset() { nominal.assign(cfg.horizon, Control{}); }
  double rate(Control u) const { return u.speed * std::tan(u.steering) / cfg.wheelbase; }

  // Grid returns 0..1 for traversable costs, infinity for blocked/unknown.
  template<class Grid, class Trailer=Solo>
  Control solve(Pose start, Control previous, const std::vector<Pose>& path,
                double speed_limit, Grid grid, Trailer initial={}) {
    if (path.empty()) throw std::invalid_argument("Empty plan");
    const auto goal = path.back();
    const double vmax = std::clamp(speed_limit,0.,cfg.max_speed);
    const double dv = cfg.acceleration*cfg.dt, ds = cfg.steering_rate*cfg.dt;
    // Blend the shifted sequence with a geometric steering proposal. Small
    // steering-rate bounds can otherwise suppress the mean of iid perturbations.
    const double dx=goal.x-start.x, dy=goal.y-start.y;
    const double side=dy*std::cos(start.yaw)-dx*std::sin(start.yaw);
    const double range=std::max(0.55,std::hypot(dx,dy));
    const double curvature=1.4*side/(range*range)+0.3*angle(goal.yaw-start.yaw)/range;
    const double guide=std::clamp(std::atan(cfg.wheelbase*curvature),
                                  -cfg.max_steering,cfg.max_steering);
    double best = std::numeric_limits<double>::infinity();
    for (int i=0; i<cfg.samples; ++i) {
      auto trailer=initial;
      auto p=start;
      auto last=previous;
      double cost=0;
      for (int j=0; j<cfg.horizon; ++j) {
        const auto base=nominal[j];
        const double v=base.speed + cfg.speed_noise*gaussian(rng);
        const double d=0.35*base.steering + 0.65*guide + cfg.steering_noise*gaussian(rng);
        Control u{
          std::clamp(std::clamp(v,last.speed-dv,last.speed+dv),0.,vmax),
          std::clamp(std::clamp(d,last.steering-ds,last.steering+ds),
                     -cfg.max_steering,cfg.max_steering)};
        samples[i*cfg.horizon+j]=u;
        const auto before=p;
        p=advance(p,u);
        const double obstacle=grid(p.x,p.y)+trailer.step(before,p);
        if (!std::isfinite(obstacle)) { cost=INFINITY; break; }
        double lateral=INFINITY, heading=0;
        for (auto q: path) {
          const double dx=p.x-q.x, dy=p.y-q.y, r=dx*dx+dy*dy;
          if (r<lateral) { lateral=r; heading=q.yaw-p.yaw; }
        }
        const double remaining=distance(p,goal);
        const double desired=std::min(vmax,1.3*remaining);
        cost+=cfg.dt*(5*lateral+1.5*(1-std::cos(heading))+4*obstacle+
          2*remaining+1.5*std::pow(u.speed-desired,2)+
          0.5*std::pow(u.speed-last.speed,2)+3*std::pow(u.steering-last.steering,2));
        last=u;
      }
      costs[i]=cost+4*distance(p,goal)+0.8*(1-std::cos(p.yaw-goal.yaw));
      best=std::min(best,costs[i]);
    }
    if (!std::isfinite(best)) throw std::runtime_error("No collision-free sample");
    // Reuse the exact bounded samples evaluated above. Do not draw fresh noise.
    reset();
    double sum=0;
    for (int i=0; i<cfg.samples; ++i) {
      if (!std::isfinite(costs[i])) continue;
      const double w=std::exp((best-costs[i])/cfg.temperature);
      sum+=w;
      for (int j=0; j<cfg.horizon; ++j) {
        const auto u=samples[i*cfg.horizon+j];
        nominal[j].speed+=w*u.speed;
        nominal[j].steering+=w*u.steering;
      }
    }
    auto p=start;
    for (auto& u: nominal) {
      u.speed/=sum;
      u.steering/=sum;
      const auto before=p;
      p=advance(p,u);
      if (!std::isfinite(grid(p.x,p.y)+initial.step(before,p))) {
        reset();
        throw std::runtime_error("Weighted trajectory blocked");
      }
    }
    const Control first=nominal.front();
    std::rotate(nominal.begin(),nominal.begin()+1,nominal.end());
    nominal.back()=nominal[cfg.horizon-2];
    return first;
  }
};
}  // namespace regression
