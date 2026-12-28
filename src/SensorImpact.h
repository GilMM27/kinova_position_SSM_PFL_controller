#pragma once
#include <Eigen/Core>
#include <mc_mujoco/SmplhContactForces.h>
#include <string>
#include <vector>

struct SensorImpact {
  std::string state = "Rest", region, body, link;
  Eigen::Vector3d offset, home, start, target;
  double settled = 0, elapsed = 0, clearance = .14, penetration = .015, stamp = -1,
         mass = 0, velocity = 0, limit = 0;
  double positionTolerance = .002;
  size_t selectedRow = 0;
  bool binding = false;
  int trial = 0;
  bool released = false;
  double releaseTime = 0;
  smplh_contact::Fixture fixture;
  void enter(std::string next) {
    state = next;
    settled = 0;
    elapsed = 0;
  }
  void fault() { enter("Fault"); }
  void advance(double dt, const Eigen::Vector3d &point, double jointError) {
    const auto &f = fixture;
    Eigen::Vector3d axis = Eigen::Map<const Eigen::Vector3d>(f.axis.data());
    Eigen::Vector3d face = Eigen::Map<const Eigen::Vector3d>(f.face.data());
    elapsed += dt;
    if (f.unexpected || f.displacement >= f.travel || !point.allFinite() ||
        (f.contacts && state != "Approach" && state != "Retract") ||
        (state == "Retract" && released && f.contacts)) {
      fault();
      return;
    }
    if (state == "Rest" || state == "Complete") {
      target = home;
      return;
    }
    if (elapsed > 10) {
      fault();
      return;
    }
    start = face - clearance * axis;
    if (state == "PreImpact") {
      target = start;
      settled = (point - start).norm() < positionTolerance && std::abs(velocity) < .005 ? settled + dt : 0;
      if (settled >= .1) {
        target = face + penetration * axis;
        enter("Approach");
        released = false;
        releaseTime = 0;
      }
    }
    if (state == "Approach") {
      if (f.contacts)
        enter("Retract");
      else if ((point - target).norm() < .001)
        fault();
    }
    if (state == "Retract") {
      target = start;
      // Require sustained separation before declaring the impact finished.
      // Brief contact gaps can occur as the spring and robot rebound.
      releaseTime = f.contacts ? 0 : releaseTime + dt;
      if (releaseTime >= .005)
        released = true;
      if (released && !f.contacts && (point - start).norm() < positionTolerance)
        enter("Return");
    }
    if (state == "Return") {
      target = home;
      settled = (point - home).norm() < positionTolerance && jointError < .01 && std::abs(velocity)<.005 ? settled+dt : 0;
      if (settled >= .1)
        enter("Complete");
    }
  }
};
