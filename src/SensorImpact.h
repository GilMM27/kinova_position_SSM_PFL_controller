#pragma once
#include <Eigen/Core>
#include <array>
#include <cmath>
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
  bool pauseBeforeApproach = false;
  int trial = 0;
  bool released = false;
  double releaseTime = 0;
  struct Fixture
  {
    bool enabled = false, unexpected = false;
    double displacement = 0, spring = 0, damping = 0, travel = 0;
    int contacts = 0;
    std::array<double, 3> face{}, axis{};
  } fixture;
  void enter(std::string next) {
    state = next;
    settled = 0;
    elapsed = 0;
  }
  void fault() { enter("Fault"); }
  void releaseApproach() {
    if (state != "PreImpactHold")
      return;
    Eigen::Vector3d axis = Eigen::Map<const Eigen::Vector3d>(fixture.axis.data());
    Eigen::Vector3d face = Eigen::Map<const Eigen::Vector3d>(fixture.face.data());
    target = face + penetration * axis;
    enter("Approach");
    released = false;
    releaseTime = 0;
  }
  void advance(double dt, const Eigen::Vector3d &point, double jointError, bool aligned = true, bool freshContactSample = true) {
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
    start = face - clearance * axis;
    if (state == "PreImpactHold") {
      target = start;
      return;
    }
    if (elapsed > 10) {
      fault();
      return;
    }
    if (state == "PreImpact") {
      target = start;
      settled = aligned && (point - start).norm() < positionTolerance && std::abs(velocity) < .005 ? settled + dt : 0;
      if (settled >= .1) {
        if (pauseBeforeApproach) {
          enter("PreImpactHold");
        } else {
          target = face + penetration * axis;
          enter("Approach");
          released = false;
          releaseTime = 0;
        }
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
      if(f.contacts) { releaseTime = 0; }
      else if(freshContactSample) { releaseTime += dt; }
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
