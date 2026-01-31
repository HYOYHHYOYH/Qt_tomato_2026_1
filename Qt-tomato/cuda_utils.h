#pragma once
#pragma once
#include <cuda_runtime.h>
#include <iostream>
#include <assert.h>

using namespace std;

#define CUDA_CHECK(call)																	   \
{                                                                                              \
cudaError_t error_code = call;                                                                 \
if (error_code != cudaSuccess)                                                                 \
{																							   \
	cerr<< "CUDA error " << error_code << " at " << __FILE__ << ":" << __LINE__;               \
	assert(0);																				   \
}																							   \
}
