/* Protocol between oriond and its NPU worker process (orion-npu). C, so the worker needs no C++
 * runtime next to the vendor library's libstdc++.
 *
 * oriond starts one worker per model instance and gives it two file descriptors:
 *   fd 3  one end of an AF_UNIX SOCK_SEQPACKET pair: fixed-size messages, one request -> one reply
 *   fd 4  a memfd of ORION_NPU_SHM_BYTES shared with oriond: the model input and the output tensors
 *
 * Sequence: the worker sends a HELLO reply by itself once the runtime library is loaded (or could
 * not be: status != 0 and `error` says why, then it exits). oriond then sends LOAD (model path,
 * NPU core mask) and gets the tensor descriptions back, then any number of RUN requests: it writes
 * the input image (uint8, NHWC, exactly input.size bytes) at ORION_NPU_INPUT_OFFSET, sends RUN, and
 * when the reply arrives the output tensors are in the shared memory at outputs[i].offset. A new
 * LOAD replaces the model. The worker exits on QUIT, when the socket closes, or when oriond dies.
 *
 * Both ends are built for the same machine, so the structs are sent as they are (fixed-width
 * fields, no padding: checked by the static assertions below). */
#ifndef ORION_NPU_PROTOCOL_H
#define ORION_NPU_PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ORION_NPU_MAGIC 0x55504E4Fu /* "ONPU" */
#define ORION_NPU_PROTOCOL_VERSION 1u

#define ORION_NPU_SOCKET_FD 3
#define ORION_NPU_SHM_FD 4

#define ORION_NPU_SHM_BYTES (48u << 20)
#define ORION_NPU_INPUT_OFFSET 0u
#define ORION_NPU_INPUT_MAX (8u << 20)
#define ORION_NPU_OUTPUT_OFFSET (8u << 20)
#define ORION_NPU_OUTPUT_MAX (40u << 20)

#define ORION_NPU_MAX_OUTPUTS 16
#define ORION_NPU_MAX_DIMS 8

enum {
  ORION_NPU_OP_HELLO = 1,
  ORION_NPU_OP_LOAD = 2,
  ORION_NPU_OP_RUN = 3,
  ORION_NPU_OP_QUIT = 4,
};

/* status values of a reply */
enum {
  ORION_NPU_OK = 0,
  ORION_NPU_ERR_LIBRARY = 1,  /* runtime library missing or without the needed symbols */
  ORION_NPU_ERR_MODEL = 2,    /* model file unreadable or rejected by the runtime */
  ORION_NPU_ERR_UNSUPPORTED = 3, /* model shape this worker cannot serve (inputs, sizes) */
  ORION_NPU_ERR_RUN = 4,      /* inference failed */
  ORION_NPU_ERR_PROTOCOL = 5, /* malformed request */
};

/* Tensor element types and layouts: the values of the runtime's rknn_tensor_type / _format /
 * _qnt_type, which are part of its ABI. */
enum { ORION_NPU_T_FLOAT32 = 0, ORION_NPU_T_FLOAT16 = 1, ORION_NPU_T_INT8 = 2, ORION_NPU_T_UINT8 = 3 };
enum { ORION_NPU_FMT_NCHW = 0, ORION_NPU_FMT_NHWC = 1, ORION_NPU_FMT_NC1HWC2 = 2, ORION_NPU_FMT_UNDEFINED = 3 };
enum { ORION_NPU_QNT_NONE = 0, ORION_NPU_QNT_DFP = 1, ORION_NPU_QNT_AFFINE = 2 };

typedef struct orion_npu_tensor {
  uint32_t n_dims;
  uint32_t dims[ORION_NPU_MAX_DIMS];
  uint32_t n_elems;
  uint32_t size;       /* bytes of the tensor in the model's own type */
  int32_t fmt;         /* ORION_NPU_FMT_* as the runtime delivers it */
  int32_t type;        /* ORION_NPU_T_* in the model */
  int32_t qnt_type;    /* ORION_NPU_QNT_* */
  int32_t zp;          /* affine quantization: real = (q - zp) * scale */
  float scale;
  /* Outputs only: where and how the worker delivers the data on each RUN. */
  uint32_t offset;     /* from the start of the shared memory */
  uint32_t bytes;      /* bytes delivered */
  int32_t out_type;    /* ORION_NPU_T_INT8 / _UINT8 (raw quantized values) or _FLOAT32 */
  char name[64];
} orion_npu_tensor;

typedef struct orion_npu_request {
  uint32_t magic;
  uint32_t version;
  uint32_t op;
  uint32_t seq;          /* echoed in the reply */
  uint32_t core_mask;    /* LOAD: 0 = auto, bit n = NPU core n */
  uint32_t input_bytes;  /* RUN: bytes written at ORION_NPU_INPUT_OFFSET */
  uint32_t reserved[2];
  char path[1024];       /* LOAD: model file */
} orion_npu_request;

typedef struct orion_npu_reply {
  uint32_t magic;
  uint32_t version;
  uint32_t op;
  uint32_t seq;
  int32_t status;        /* ORION_NPU_OK or ORION_NPU_ERR_* */
  int32_t runtime_code;  /* the runtime's own error code when it failed, else 0 */
  uint32_t infer_us;     /* RUN: time inside the runtime (set input, run, get outputs) */
  uint32_t n_outputs;    /* LOAD */
  orion_npu_tensor input;                           /* LOAD */
  orion_npu_tensor outputs[ORION_NPU_MAX_OUTPUTS];  /* LOAD */
  char api_version[64];  /* LOAD: runtime version */
  char drv_version[64];  /* LOAD: kernel driver version */
  char library[256];     /* HELLO: path of the runtime library loaded */
  char error[256];       /* human-readable reason when status != 0 */
} orion_npu_reply;

#ifdef __cplusplus
}
static_assert(sizeof(orion_npu_tensor) == 4 + 4 * ORION_NPU_MAX_DIMS + 4 * 10 + 64, "orion_npu_tensor has padding");
static_assert(sizeof(orion_npu_request) == 32 + 1024, "orion_npu_request has padding");
static_assert(sizeof(orion_npu_reply) ==
                  32 + sizeof(orion_npu_tensor) * (1 + ORION_NPU_MAX_OUTPUTS) + 64 + 64 + 256 + 256,
              "orion_npu_reply has padding");
#else
_Static_assert(sizeof(orion_npu_tensor) == 4 + 4 * ORION_NPU_MAX_DIMS + 4 * 10 + 64, "orion_npu_tensor has padding");
_Static_assert(sizeof(orion_npu_request) == 32 + 1024, "orion_npu_request has padding");
_Static_assert(sizeof(orion_npu_reply) ==
                   32 + sizeof(orion_npu_tensor) * (1 + ORION_NPU_MAX_OUTPUTS) + 64 + 64 + 256 + 256,
               "orion_npu_reply has padding");
#endif

#endif /* ORION_NPU_PROTOCOL_H */
