#pragma once

#include <cmath>
#include <cstdint>

namespace rover_autonomy::depth {

#ifdef __CUDACC__
#define DEPTH_HD __host__ __device__
#else
#define DEPTH_HD
#endif

struct Ray { float x, y, norm2; };
struct Sample { float x, y, z; };
// Tyre/module dimensions and signed axle offsets from private/team/w52.patch.
// Unlike that point mask, test the whole camera-to-return segment.
struct SelfWheel {
  float x, y, offset, cosine, sine;
  int sweep_count = 0;
  float sweep_padding = 0.f, sweep_cosine[96]{}, sweep_sine[96]{};
};
struct SelfOcclusion {
  SelfWheel wheels[4]{};
  int count = 0;
  bool full_sweep = true;
  float radius = 0, half_width = 0, module_radius = 0;
  float rotation[9]{}, origin[3]{};  // sensor -> chassis, on either face
};
struct Projection {
  float rotation[9], origin[3], min_z, max_z, max_range2, scale;
  SelfOcclusion self;
};

struct Classification {
  float origin[3], base_height, floor_clear_range;
  double plane[3], climbable_height, obstacle_max, floor_band, support_band, noise;
  bool supported;
};

enum Mask : uint8_t {
  traversable = 1, steep = 2, physical_face = 4,
  obstacle = 8, below = 16, floor = 32
};

DEPTH_HD inline bool slab(float p, float d, float low, float high, float & a, float & b)
{
  if (fabsf(d) < 1.e-8f) {return p >= low && p <= high;}
  const float t0 = (low-p)/d, t1 = (high-p)/d;
  a = fmaxf(a,fminf(t0,t1)); b = fminf(b,fmaxf(t0,t1));
  return a <= b;
}

DEPTH_HD inline bool quadratic(float aa, float bb, float cc, float & a, float & b)
{
  if (aa < 1.e-12f) {return cc <= 0.f;}
  const float disc = bb*bb-aa*cc;
  if (disc < 0.f) {return false;}
  const float root = sqrtf(disc);
  a = fmaxf(a,(-bb-root)/aa); b = fminf(b,(-bb+root)/aa);
  return a <= b;
}

DEPTH_HD inline bool self_occluded(const Sample & direction, float range, const SelfOcclusion & s)
{
  if (!s.count || !(range > 0.f)) {return false;}
  const auto * r = s.rotation;
  const float dx = r[0]*direction.x+r[1]*direction.y+r[2]*direction.z;
  const float dy = r[3]*direction.x+r[4]*direction.y+r[5]*direction.z;
  const float dz = r[6]*direction.x+r[7]*direction.y+r[8]*direction.z;
  for (int i = 0; i < s.count; ++i) {
    const auto & w = s.wheels[i];
    const float x = s.origin[0]-w.x, y = s.origin[1]-w.y, z = s.origin[2];
    for (int module = 0; module < 2; ++module) {
      const float radius = module ? s.module_radius : s.radius;
      float a = 0.f, b = range;
      if (s.full_sweep) {
        const float outer = fabsf(w.offset)+(module ? radius : s.half_width);
        // Union over steering: sphere clipped to the cylinder's height and
        // (for the tyre) outside the central hole. No assumed startup angle.
        if (!slab(z,dz,-radius,radius,a,b) ||
            !quadratic(dx*dx+dy*dy+dz*dz,x*dx+y*dy+z*dz,
              x*x+y*y+z*z-outer*outer-radius*radius,a,b)) {continue;}
        const float inner = module ? 0.f : fmaxf(0.f,fabsf(w.offset)-s.half_width);
        const float xa = x+a*dx, ya = y+a*dy, xb = x+b*dx, yb = y+b*dy;
        if (fmaxf(xa*xa+ya*ya,xb*xb+yb*yb) < inner*inner) {continue;}
        if (!w.sweep_count) {return true;}
      }
      // Midpoint cylinders, inflated by a rotation displacement bound, cover
      // every legal steering angle. The coarse full-circle envelope above
      // rejects distant rays cheaply; it is not itself an occlusion verdict.
      const int count = s.full_sweep ? w.sweep_count : 1;
      const float pad = s.full_sweep ? w.sweep_padding : 0.f;
      for (int j = 0; j < count; ++j) {
        const float cs = s.full_sweep ? w.sweep_cosine[j] : w.cosine;
        const float sn = s.full_sweep ? w.sweep_sine[j] : w.sine;
        const float along = x*cs+y*sn, across = -x*sn+y*cs;
        const float da = dx*cs+dy*sn, dc = -dx*sn+dy*cs;
        const float low = (module ? fminf(0.f,w.offset)-radius : w.offset-s.half_width)-pad;
        const float high = (module ? fmaxf(0.f,w.offset)+radius : w.offset+s.half_width)+pad;
        a = 0.f; b = range;
        if (slab(across,dc,low,high,a,b) &&
            quadratic(da*da+dz*dz,along*da+z*dz,
              along*along+z*z-(radius+pad)*(radius+pad),a,b)) {return true;}
      }
    }
  }
  return false;
}

DEPTH_HD inline Sample project_pixel(const Ray & ray, float z, const Projection & p)
{
  z *= p.scale;
  if (!(z >= p.min_z && z <= p.max_z && z * z * ray.norm2 <= p.max_range2) ||
      self_occluded({ray.x,ray.y,1.f},z,p.self)) {
    return {0.f, 0.f, NAN};
  }
  const float x = ray.x * z, y = ray.y * z;
  const auto * r = p.rotation;
  return {
    (x*r[0] + y*r[1] + z*r[2]) + p.origin[0],
    (x*r[3] + y*r[4] + z*r[5]) + p.origin[1],
    (x*r[6] + y*r[7] + z*r[8]) + p.origin[2]};
}

inline double height_residual(const Sample & point, const Classification & p)
{
  return point.z - ((point.x-p.origin[0])*p.plane[0] +
         (point.y-p.origin[1])*p.plane[1] + p.plane[2]);
}

inline uint8_t classify_pixel(const Sample & point, uint8_t mask, const Classification & p)
{
  const float x = point.x-p.origin[0], y = point.y-p.origin[1], z = point.z-p.origin[2];
  const double res = height_residual(point, p);
  const double ray_height = fabs(z - x*p.plane[0] - y*p.plane[1]);
  const double tolerance = fmax(p.floor_band, p.noise * sqrtf(x*x+y*y+z*z) * ray_height);
  const float wheel_height = point.z + p.base_height;
  const bool raised = res > p.climbable_height + tolerance;
  const bool wheel_raised = wheel_height > p.climbable_height + tolerance;
  const bool face = mask & physical_face, terrain = mask & traversable, hard = mask & steep;
  const bool high = (raised && wheel_raised) || (face && (raised || wheel_raised));
  const bool blocked = ((high && (!terrain || face)) || (hard && wheel_raised && res > tolerance)) &&
    fmin(res,wheel_height) <= p.obstacle_max;
  const double floor_tol = fmax(p.support_band, tolerance);
  const bool deep = res < -fmax(2*p.floor_band, floor_tol) && !terrain;
  const bool ground = ((p.supported && fabs(res) <= floor_tol) || terrain) &&
    !hard && !blocked && hypotf(x,y) <= p.floor_clear_range;
  return (blocked ? obstacle : 0) | (deep ? below : 0) | (ground ? floor : 0);
}

inline constexpr int threads_per_block = 256;

#undef DEPTH_HD
}  // namespace rover_autonomy::depth
