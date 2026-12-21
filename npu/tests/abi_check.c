/* Compile-time comparison of src/rknn_abi.h with Rockchip's real rknn_api.h. Built only when the
 * real header is supplied (it is not redistributable, so it is not in this repository):
 *
 *   cmake -S npu -B build/npu-host -DORION_RKNN_API_HEADER=/path/to/rknn_api.h
 *
 * If this file compiles, every struct size, field offset, constant and function signature that
 * orion-npu relies on matches that header. */
#include <stddef.h>

#include ORION_RKNN_API_HEADER_QUOTED
#include "rknn_abi.h"

#define SAME_SIZE(ours, theirs) _Static_assert(sizeof(ours) == sizeof(theirs), "size of " #theirs)
#define SAME_FIELD(ours, theirs, field)                                                             \
  _Static_assert(offsetof(ours, field) == offsetof(theirs, field), "offset of " #theirs "." #field); \
  _Static_assert(sizeof(((ours*)0)->field) == sizeof(((theirs*)0)->field), "size of " #theirs "." #field)

#define SAME_CONST(ours, theirs) _Static_assert((int)(ours) == (int)(theirs), "value of " #theirs)

SAME_SIZE(orn_rknn_context, rknn_context);

SAME_SIZE(orn_rknn_input_output_num, rknn_input_output_num);
SAME_FIELD(orn_rknn_input_output_num, rknn_input_output_num, n_input);
SAME_FIELD(orn_rknn_input_output_num, rknn_input_output_num, n_output);

SAME_SIZE(orn_rknn_tensor_attr, rknn_tensor_attr);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, index);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, n_dims);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, dims);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, name);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, n_elems);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, size);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, fmt);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, type);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, qnt_type);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, fl);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, zp);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, scale);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, w_stride);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, size_with_stride);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, pass_through);
SAME_FIELD(orn_rknn_tensor_attr, rknn_tensor_attr, h_stride);

SAME_SIZE(orn_rknn_sdk_version, rknn_sdk_version);
SAME_FIELD(orn_rknn_sdk_version, rknn_sdk_version, api_version);
SAME_FIELD(orn_rknn_sdk_version, rknn_sdk_version, drv_version);

SAME_SIZE(orn_rknn_input, rknn_input);
SAME_FIELD(orn_rknn_input, rknn_input, index);
SAME_FIELD(orn_rknn_input, rknn_input, buf);
SAME_FIELD(orn_rknn_input, rknn_input, size);
SAME_FIELD(orn_rknn_input, rknn_input, pass_through);
SAME_FIELD(orn_rknn_input, rknn_input, type);
SAME_FIELD(orn_rknn_input, rknn_input, fmt);

SAME_SIZE(orn_rknn_output, rknn_output);
SAME_FIELD(orn_rknn_output, rknn_output, want_float);
SAME_FIELD(orn_rknn_output, rknn_output, is_prealloc);
SAME_FIELD(orn_rknn_output, rknn_output, index);
SAME_FIELD(orn_rknn_output, rknn_output, buf);
SAME_FIELD(orn_rknn_output, rknn_output, size);

SAME_CONST(ORN_RKNN_MAX_DIMS, RKNN_MAX_DIMS);
SAME_CONST(ORN_RKNN_MAX_NAME_LEN, RKNN_MAX_NAME_LEN);
SAME_CONST(ORN_RKNN_QUERY_IN_OUT_NUM, RKNN_QUERY_IN_OUT_NUM);
SAME_CONST(ORN_RKNN_QUERY_INPUT_ATTR, RKNN_QUERY_INPUT_ATTR);
SAME_CONST(ORN_RKNN_QUERY_OUTPUT_ATTR, RKNN_QUERY_OUTPUT_ATTR);
SAME_CONST(ORN_RKNN_QUERY_SDK_VERSION, RKNN_QUERY_SDK_VERSION);
SAME_CONST(ORN_RKNN_TENSOR_FLOAT32, RKNN_TENSOR_FLOAT32);
SAME_CONST(ORN_RKNN_TENSOR_FLOAT16, RKNN_TENSOR_FLOAT16);
SAME_CONST(ORN_RKNN_TENSOR_INT8, RKNN_TENSOR_INT8);
SAME_CONST(ORN_RKNN_TENSOR_UINT8, RKNN_TENSOR_UINT8);
SAME_CONST(ORN_RKNN_TENSOR_NCHW, RKNN_TENSOR_NCHW);
SAME_CONST(ORN_RKNN_TENSOR_NHWC, RKNN_TENSOR_NHWC);
SAME_CONST(ORN_RKNN_TENSOR_NC1HWC2, RKNN_TENSOR_NC1HWC2);
SAME_CONST(ORN_RKNN_TENSOR_QNT_NONE, RKNN_TENSOR_QNT_NONE);
SAME_CONST(ORN_RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC, RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC);
SAME_CONST(ORN_RKNN_NPU_CORE_0, RKNN_NPU_CORE_0);
SAME_CONST(ORN_RKNN_NPU_CORE_1, RKNN_NPU_CORE_1);
SAME_CONST(ORN_RKNN_NPU_CORE_2, RKNN_NPU_CORE_2);
_Static_assert(sizeof(rknn_tensor_format) == sizeof(int32_t), "enum size");

/* Function signatures: assigning the real functions to our pointer types must compile without a
 * diagnostic (the build uses -Werror for this file). The enum parameters are int-sized. */
static void check_signatures(void) {
  int (*a)(rknn_context*, void*, uint32_t, uint32_t, rknn_init_extend*) = rknn_init;
  int (*b)(rknn_context) = rknn_destroy;
  int (*c)(rknn_context, rknn_query_cmd, void*, uint32_t) = rknn_query;
  int (*d)(rknn_context, uint32_t, rknn_input[]) = rknn_inputs_set;
  int (*e)(rknn_context, rknn_run_extend*) = rknn_run;
  int (*f)(rknn_context, uint32_t, rknn_output[], rknn_output_extend*) = rknn_outputs_get;
  int (*g)(rknn_context, uint32_t, rknn_output[]) = rknn_outputs_release;
  int (*h)(rknn_context, rknn_core_mask) = rknn_set_core_mask;
  (void)a, (void)b, (void)c, (void)d, (void)e, (void)f, (void)g, (void)h;
}

void orion_rknn_abi_check_unused(void) { (void)check_signatures; }
