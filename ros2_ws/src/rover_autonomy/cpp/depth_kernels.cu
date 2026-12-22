#include "depth_kernels.hpp"

#include <cuda_runtime.h>
#include <memory>

namespace rover_autonomy::depth {
namespace {
template<class T> struct Buffer {
  T * data = nullptr;
  size_t capacity = 0;

  ~Buffer() { if (data) {cudaFree(data);} }
  bool reserve(size_t count)
  {
    if (count <= capacity) {
      return true;
    }
    if (data) {
      cudaFree(data);
      data = nullptr;
    }
    capacity = 0;
    if (cudaMalloc(reinterpret_cast<void **>(&data), count * sizeof(T)) != cudaSuccess) {
      return false;
    }
    capacity = count;
    return true;
  }
  bool upload(const T * source, size_t count, cudaStream_t stream)
  {
    return reserve(count) &&
           cudaMemcpyAsync(data, source, count * sizeof(T), cudaMemcpyHostToDevice, stream) == cudaSuccess;
  }
  bool download(T * target, size_t count, cudaStream_t stream)
  {
    return cudaMemcpyAsync(target, data, count * sizeof(T), cudaMemcpyDeviceToHost, stream) == cudaSuccess;
  }
};

__global__ void project(const Ray * rays, const float * z, size_t count, Projection p, Sample * points)
{
  const size_t i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i < count) {
    points[i] = project_pixel(rays[i], z[i], p);
  }
}

unsigned blocks(size_t count) { return (count + threads_per_block - 1) / threads_per_block; }
}  // namespace

struct Device {
  cudaStream_t stream = nullptr;
  Buffer<Ray> rays;
  Buffer<float> depth;
  Buffer<Sample> points;
  ~Device()
  {
    if (stream) {
      cudaStreamSynchronize(stream);
      cudaStreamDestroy(stream);
    }
  }
};

Device * create_device()
{
  int count = 0;
  if (cudaGetDeviceCount(&count) != cudaSuccess || count == 0) {
    return nullptr;
  }
  auto device = std::make_unique<Device>();
  if (cudaStreamCreateWithFlags(&device->stream, cudaStreamNonBlocking) != cudaSuccess) {
    return nullptr;
  }
  return device.release();
}

void destroy_device(Device * device) { delete device; }

bool cuda_project(Device * d, const Ray * rays, const float * z, size_t count, bool new_profile,
  const Projection & p, Sample * out)
{
  if (!d->points.reserve(count) || (new_profile && !d->rays.upload(rays, count, d->stream)) ||
      !d->depth.upload(z, count, d->stream)) {
    return false;
  }
  project<<<blocks(count), threads_per_block, 0, d->stream>>>(
    d->rays.data, d->depth.data, count, p, d->points.data);
  return cudaGetLastError() == cudaSuccess && d->points.download(out, count, d->stream) &&
         cudaStreamSynchronize(d->stream) == cudaSuccess;
}

}  // namespace rover_autonomy::depth
