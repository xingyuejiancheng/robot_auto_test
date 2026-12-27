// C ABI for reusing the repository's Nav2 MPPI core in synchronous Gazebo steps.
#include "../controller/mppi.hpp"
using namespace regression;

extern "C" double steering(const double *state, const double *points, int count,
                           double speed, double previous) {
  try {
    static MPPI tracker([]{
      Config cfg;
      cfg.dt=.2;
      cfg.horizon=16;
      cfg.samples=192;
      cfg.wheelbase=2.36;
      cfg.max_speed=2.2;
      cfg.steering_noise=.042;
      cfg.temperature=.08;
      cfg.steering_rate=.22;
      return cfg;
    }());
    std::vector<Pose> path;
    for(int i=0;i<count;++i)
      path.push_back({points[3*i],points[3*i+1],points[3*i+2]});
    // The articulated safety supervisor checks the complete train separately.
    const auto u=tracker.solve({state[0],state[1],state[2]}, {speed,previous}, path,
                               2.2, [](double,double){return 0.;});
    return u.steering;
  } catch (...) {
    return NAN;
  }
}
