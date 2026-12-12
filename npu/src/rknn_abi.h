/* The part of Rockchip's RKNN runtime ABI (librknnrt.so, API 1.4 .. 2.x, 64-bit) that orion-npu
 * uses, declared here from the published interface so that no vendor header is needed to build.
 * Rockchip's rknn_api.h is not redistributable; these are our own declarations of the same
 * function signatures, constants and struct layouts.
 *
 * npu/tests/abi_check.c compares every size and field offset below with the real header when one
 * is supplied (cmake -DORION_RKNN_API_HEADER=/path/to/rknn_api.h); see npu/README.md. */
#ifndef ORION_RKNN_ABI_H
#define ORION_RKNN_ABI_H

#include <stdint.h>

#define ORN_RKNN_MAX_DIMS 16
#define ORN_RKNN_MAX_NAME_LEN 256

typedef uint64_t orn_rknn_context;

/* rknn_query commands */
enum {
  ORN_RKNN_QUERY_IN_OUT_NUM = 0,
  ORN_RKNN_QUERY_INPUT_ATTR = 1,
  ORN_RKNN_QUERY_OUTPUT_ATTR = 2,
  ORN_RKNN_QUERY_SDK_VERSION = 5,
};

/* tensor types / formats / quantization: same values as ORION_NPU_T_* etc. in npu_protocol.h */
enum { ORN_RKNN_TENSOR_FLOAT32 = 0, ORN_RKNN_TENSOR_FLOAT16 = 1, ORN_RKNN_TENSOR_INT8 = 2, ORN_RKNN_TENSOR_UINT8 = 3 };
enum { ORN_RKNN_TENSOR_NCHW = 0, ORN_RKNN_TENSOR_NHWC = 1, ORN_RKNN_TENSOR_NC1HWC2 = 2, ORN_RKNN_TENSOR_UNDEFINED = 3 };
enum { ORN_RKNN_TENSOR_QNT_NONE = 0, ORN_RKNN_TENSOR_QNT_DFP = 1, ORN_RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC = 2 };

/* rknn_set_core_mask: bit n = NPU core n (0 = let the driver choose) */
enum { ORN_RKNN_NPU_CORE_AUTO = 0, ORN_RKNN_NPU_CORE_0 = 1, ORN_RKNN_NPU_CORE_1 = 2, ORN_RKNN_NPU_CORE_2 = 4 };

typedef struct orn_rknn_input_output_num {
  uint32_t n_input;
  uint32_t n_output;
} orn_rknn_input_output_num;

typedef struct orn_rknn_tensor_attr {
  uint32_t index;
  uint32_t n_dims;
  uint32_t dims[ORN_RKNN_MAX_DIMS];
  char name[ORN_RKNN_MAX_NAME_LEN];
  uint32_t n_elems;
  uint32_t size;
  int32_t fmt;      /* enum in the vendor header (int-sized) */
  int32_t type;
  int32_t qnt_type;
  int8_t fl;
  int32_t zp;
  float scale;
  uint32_t w_stride;
  uint32_t size_with_stride;
  uint8_t pass_through;
  uint32_t h_stride;
} orn_rknn_tensor_attr;

typedef struct orn_rknn_sdk_version {
  char api_version[256];
  char drv_version[256];
} orn_rknn_sdk_version;

typedef struct orn_rknn_input {
  uint32_t index;
  void* buf;
  uint32_t size;
  uint8_t pass_through;
  int32_t type;
  int32_t fmt;
} orn_rknn_input;

typedef struct orn_rknn_output {
  uint8_t want_float;
  uint8_t is_prealloc;
  uint32_t index;
  void* buf;
  uint32_t size;
} orn_rknn_output;

/* Function types (the trailing "extend" pointers are optional structs; we always pass NULL). */
typedef int (*orn_rknn_init_fn)(orn_rknn_context* ctx, void* model, uint32_t size, uint32_t flag, void* extend);
typedef int (*orn_rknn_destroy_fn)(orn_rknn_context ctx);
typedef int (*orn_rknn_query_fn)(orn_rknn_context ctx, int cmd, void* info, uint32_t size);
typedef int (*orn_rknn_inputs_set_fn)(orn_rknn_context ctx, uint32_t n_inputs, orn_rknn_input inputs[]);
typedef int (*orn_rknn_run_fn)(orn_rknn_context ctx, void* extend);
typedef int (*orn_rknn_outputs_get_fn)(orn_rknn_context ctx, uint32_t n_outputs, orn_rknn_output outputs[], void* extend);
typedef int (*orn_rknn_outputs_release_fn)(orn_rknn_context ctx, uint32_t n_outputs, orn_rknn_output outputs[]);
typedef int (*orn_rknn_set_core_mask_fn)(orn_rknn_context ctx, int core_mask);

#endif /* ORION_RKNN_ABI_H */
