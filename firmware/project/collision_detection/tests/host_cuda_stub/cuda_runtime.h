#ifndef COLLISION_TESTS_HOST_CUDA_STUB_CUDA_RUNTIME_H_
#define COLLISION_TESTS_HOST_CUDA_STUB_CUDA_RUNTIME_H_

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define __device__
#define __host__

typedef int cudaError_t;

template <typename T>
cudaError_t cudaMalloc(T** pointer, size_t size) {
  *pointer = static_cast<T*>(malloc(size));
  return *pointer == NULL ? 1 : 0;
}

inline cudaError_t cudaMemset(void* pointer, int value, size_t size) {
  memset(pointer, value, size);
  return 0;
}

inline cudaError_t cudaFree(void* pointer) {
  free(pointer);
  return 0;
}

#endif  // COLLISION_TESTS_HOST_CUDA_STUB_CUDA_RUNTIME_H_
