#pragma once

#include "depth_pipeline.hpp"
#include "depth_occlusion.hpp"
#include "recovery_terrain.hpp"

#include <iostream>

namespace d = rover_autonomy::depth;
namespace r = rover_autonomy::recovery;

void require(bool value, const char * reason)
{
  if (!value) {throw std::runtime_error(reason);}
}

d::Capture capture(double time, d::XY position, double face, double yaw, bool shoe, bool blackout,
  float shoe_low = -.06f, float shoe_high = .06f)
{
  d::Capture f{};
  f.stamp = time;
  f.base.translation = d::XYZ(position.x(),position.y(),.1);
  f.base.rotation = Eigen::AngleAxisd(yaw,d::XYZ::UnitZ()).toRotationMatrix();
  f.intrinsics = {400.,400.,319.5,239.5};
  f.camera.translation = d::XYZ(.21,0.,face*.004);
  f.camera.rotation << 0.,0.,1., -face,0.,0., 0.,-face,0.;
  auto pixels = std::make_shared<std::vector<float>>(640*480,0.f);
  for (int v = 0; v < 480; ++v) {
    for (int u = 0; u < 640; ++u) {
      const d::XYZ ray = f.base.rotation*f.camera.rotation*d::XYZ((u-f.intrinsics.cx)/f.intrinsics.fx,
        (v-f.intrinsics.cy)/f.intrinsics.fy,1.);
      const d::XYZ origin = f.base.world(f.camera.translation);
      float z = ray.z() < 0. ? float(std::min(4.,-origin.z()/ray.z())) : 4.f;
      float entry = 0.f, exit = z;
      if (shoe && d::slab(float(origin.x()),float(ray.x()),.9f,1.1f,entry,exit) &&
          d::slab(float(origin.y()),float(ray.y()),shoe_low,shoe_high,entry,exit) &&
          d::slab(float(origin.z()),float(ray.z()),0.f,.07f,entry,exit)) {z = entry;}
      (*pixels)[v*640+u] = blackout ? 0.f : z;
    }
  }
  f.image = {std::shared_ptr<const uint8_t>(pixels,reinterpret_cast<const uint8_t *>(pixels->data())),
    640,480,640*4,true,false,1.};
  d::SelfGeometry geometry;
  geometry.radius = d::self_tyre_radius; geometry.half_width = d::self_tyre_width/2;
  geometry.module_radius = .04;
  for (const auto & w : d::self_wheel_geometry) {
    geometry.wheels.push_back({"wheel",w[0],w[1],w[2],w[3],w[4]});
  }
  auto physical = f.camera;
  physical.rotation.row(1) *= face; physical.rotation.row(2) *= face;
  physical.translation.z() *= face;
  f.self = geometry.model(physical,d::SteeringDegrees{});
  return f;
}
