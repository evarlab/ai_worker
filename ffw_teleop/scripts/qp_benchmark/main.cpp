// Compare the same VR QP through installed baseline/candidate libraries.
// No ROS node, communication, hardware SDK, or actuator publisher is created.
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include "controllers/ai_worker/vr_controller.hpp"

using Solver = cyclo_motion_controller::kinematics::KinematicsSolver;
using Vec6 = cyclo_motion_controller::common::Vector6d;
class InspectableVR : public cyclo_motion_controller::controllers::VRController
{
public:
  using VRController::VRController;
  int variables() const {return nx_;}
  void tightenForComparison()
  {
#ifdef OSQP_EIGEN_OSQP_IS_V1
    OSQPSettings settings = *solver_.solver()->settings;
    settings.eps_abs = settings.eps_rel = 1e-9;
    settings.max_iter = 100000;
    osqp_update_settings(solver_.solver().get(), &settings);
#else
    osqp_update_eps_abs(solver_.workspace().get(), 1e-9);
    osqp_update_eps_rel(solver_.workspace().get(), 1e-9);
    osqp_update_max_iter(solver_.workspace().get(), 100000);
#endif
  }
  bool resolveStrict(Eigen::VectorXd & velocity)
  {
    tightenForComparison();
    if (solver_.solveProblem() != OsqpEigen::ErrorExitFlag::NoError ||
        solver_.getStatus() != OsqpEigen::Status::Solved) {return false;}
    velocity = solver_.getSolution().head(velocity.size());
    return true;
  }
  double violation()
  {
    const Eigen::VectorXd values = A_ds_*solver_.getSolution();
    double result = 0.;
    for (int i=0; i<values.size(); ++i) {
      result = std::max(result, std::max(l_ds_[i]-values[i], values[i]-u_ds_[i]));
    }
    return result;
  }
};

int main(int argc, char **argv)
{
  if (argc != 4 && argc != 5) {std::cerr << "URDF SRDF joint-snapshot.txt [strict] required\n"; return 2;}
  const bool strict = argc == 5 && std::string(argv[4]) == "strict";
  auto robot = std::make_shared<Solver>(argv[1], argv[2]);
  std::map<std::string, double> snapshot;
  std::ifstream input(argv[3]);
  std::string name; double value;
  while (input >> name >> value) {snapshot[name] = value;}
  const auto names = robot->getJointNames();
  Eigen::VectorXd base(names.size());
  for (std::size_t i=0; i<names.size(); ++i) {base[i] = snapshot.at(names[i]);}
  InspectableVR controller(robot, .01);
  controller.setControllerParams(1000., 50., .05, .02);
  Vec6 weight; weight << 10., 10., 10., 1., 1., 1.;
  controller.setWeight({{"arm_l_link7", weight}, {"arm_r_link7", weight}},
                       Eigen::VectorXd::Constant(names.size(), .1));
  std::cout << std::setprecision(15);
  for (int sample=0; sample<8; ++sample) {
    Eigen::VectorXd q = base;
    for (std::size_t i=0; i<names.size(); ++i) {
      if (names[i].rfind("arm_",0)==0) {
        q[i] += .05*std::sin(sample*.5+i);
        const auto bounds = robot->getJointPositionLimit();
        q[i] = std::clamp(q[i], bounds.first[i], bounds.second[i]);
      }
    }
    robot->updateState(q, Eigen::VectorXd::Zero(q.size()));
    Vec6 desired; desired << .02*std::sin(sample), .015*std::cos(sample), .01,
                             .03*std::cos(sample*.3), .02, .01*std::sin(sample*.3);
    controller.setDesiredTaskVel({{"arm_l_link7",desired}, {"arm_r_link7",-desired}});
    const auto pairs = robot->getCollisionPairDistances(true,false,false);
    int near = 0; for (const auto &pair:pairs) {if (pair.distance <= .05) {++near;}}
    for (int iteration=0; iteration<3; ++iteration) {
      Eigen::VectorXd velocity = Eigen::VectorXd::Zero(q.size());
      const auto start = std::chrono::steady_clock::now();
      bool solved = controller.getOptJointVel(velocity);
      if (strict && solved) {solved = controller.resolveStrict(velocity);}
      const double ms = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
      std::cout << "{\"case\":" << sample << ",\"iteration\":" << iteration
                << ",\"strict\":" << (strict?"true":"false")
                << ",\"solved\":" << (solved?"true":"false") << ",\"variables\":" << controller.variables()
                << ",\"collision_pairs\":" << pairs.size() << ",\"near_pairs\":" << near
                << ",\"solve_ms\":" << ms << ",\"constraint_violation\":" << (solved?controller.violation():-1.)
                << ",\"velocity\":[";
      for (int i=0; i<velocity.size(); ++i) {if(i) {std::cout << ',';} std::cout << velocity[i];}
      std::cout << "]}\n";
    }
  }
}
