#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "arcface.h"
#include "file_utils.h"

static void dump_tensor_attr_arc(rknn_tensor_attr *attr) {
    printf("  index=%d, name=%s, n_dims=%d, dims=[%d, %d, %d, %d], n_elems=%d, size=%d, fmt=%s, type=%s, qnt_type=%s, "
           "zp=%d, scale=%f\n",
           attr->index, attr->name, attr->n_dims, attr->dims[0], attr->dims[1], attr->dims[2], attr->dims[3],
           attr->n_elems, attr->size, get_format_string(attr->fmt), get_type_string(attr->type),
           get_qnt_type_string(attr->qnt_type), attr->zp, attr->scale);
}

int init_arcface_model(const char *model_path, arcface_context_t *app_ctx) {
    int ret;
    int model_len = 0;
    char *model = NULL;
    rknn_context ctx = 0;

    memset(app_ctx, 0, sizeof(arcface_context_t));

    model_len = read_data_from_file(model_path, &model);
    if (model == NULL) {
        printf("arcface load_model fail: %s\n", model_path);
        return -1;
    }

    ret = rknn_init(&ctx, model, model_len, 0, NULL);
    free(model);
    if (ret < 0) {
        printf("arcface rknn_init fail! ret=%d\n", ret);
        return -1;
    }

    rknn_input_output_num io_num;
    ret = rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num));
    if (ret != RKNN_SUCC) {
        printf("arcface rknn_query io_num fail! ret=%d\n", ret);
        rknn_destroy(ctx);
        return -1;
    }
    printf("arcface model input num: %d, output num: %d\n", io_num.n_input, io_num.n_output);
    if (io_num.n_input < 1 || io_num.n_output < 1) {
        printf("arcface unexpected io_num\n");
        rknn_destroy(ctx);
        return -1;
    }

    rknn_tensor_attr *input_attrs = (rknn_tensor_attr *)calloc(io_num.n_input, sizeof(rknn_tensor_attr));
    rknn_tensor_attr *output_attrs = (rknn_tensor_attr *)calloc(io_num.n_output, sizeof(rknn_tensor_attr));
    if (input_attrs == NULL || output_attrs == NULL) {
        printf("arcface calloc attrs fail\n");
        free(input_attrs);
        free(output_attrs);
        rknn_destroy(ctx);
        return -1;
    }

    input_attrs[0].index = 0;
    ret = rknn_query(ctx, RKNN_QUERY_INPUT_ATTR, &input_attrs[0], sizeof(rknn_tensor_attr));
    if (ret != RKNN_SUCC) {
        printf("arcface query input attr fail! ret=%d\n", ret);
        goto fail;
    }
    output_attrs[0].index = 0;
    ret = rknn_query(ctx, RKNN_QUERY_OUTPUT_ATTR, &output_attrs[0], sizeof(rknn_tensor_attr));
    if (ret != RKNN_SUCC) {
        printf("arcface query output attr fail! ret=%d\n", ret);
        goto fail;
    }
    printf("arcface input:\n");
    dump_tensor_attr_arc(&input_attrs[0]);
    printf("arcface output:\n");
    dump_tensor_attr_arc(&output_attrs[0]);

    if (input_attrs[0].fmt == RKNN_TENSOR_NCHW) {
        app_ctx->model_channel = input_attrs[0].dims[1];
        app_ctx->model_height = input_attrs[0].dims[2];
        app_ctx->model_width = input_attrs[0].dims[3];
    } else {
        app_ctx->model_height = input_attrs[0].dims[1];
        app_ctx->model_width = input_attrs[0].dims[2];
        app_ctx->model_channel = input_attrs[0].dims[3];
    }
    // 输出维度直接取 n_elems（[1, 512] -> 512）
    app_ctx->emb_dim = output_attrs[0].n_elems;

    if (app_ctx->model_width != 112 || app_ctx->model_height != 112 || app_ctx->model_channel != 3) {
        printf("arcface unexpected input shape %dx%dx%d (expect 112x112x3)\n",
               app_ctx->model_width, app_ctx->model_height, app_ctx->model_channel);
        goto fail;
    }
    if (app_ctx->emb_dim <= 0) {
        printf("arcface unexpected output dim %d\n", app_ctx->emb_dim);
        goto fail;
    }

    app_ctx->rknn_ctx = ctx;
    app_ctx->io_num = io_num;
    app_ctx->input_attrs = input_attrs;
    app_ctx->output_attrs = output_attrs;
    printf("arcface model loaded: input %dx%dx%d, emb_dim=%d\n",
           app_ctx->model_width, app_ctx->model_height, app_ctx->model_channel, app_ctx->emb_dim);
    return 0;

fail:
    free(input_attrs);
    free(output_attrs);
    rknn_destroy(ctx);
    return -1;
}

int release_arcface_model(arcface_context_t *app_ctx) {
    if (app_ctx->input_attrs != NULL) {
        free(app_ctx->input_attrs);
        app_ctx->input_attrs = NULL;
    }
    if (app_ctx->output_attrs != NULL) {
        free(app_ctx->output_attrs);
        app_ctx->output_attrs = NULL;
    }
    if (app_ctx->rknn_ctx != 0) {
        rknn_destroy(app_ctx->rknn_ctx);
        app_ctx->rknn_ctx = 0;
    }
    return 0;
}

int inference_arcface_model(arcface_context_t *app_ctx, const unsigned char *rgb,
                            float *out_emb, int out_emb_cap) {
    int ret;
    rknn_input inputs[1];
    rknn_output outputs[1];

    if (app_ctx->rknn_ctx == 0 || rgb == NULL || out_emb == NULL) return -1;

    memset(inputs, 0, sizeof(inputs));
    memset(outputs, 0, sizeof(outputs));

    inputs[0].index = 0;
    inputs[0].type = RKNN_TENSOR_UINT8;
    inputs[0].fmt = RKNN_TENSOR_NHWC;
    inputs[0].size = (uint32_t)(app_ctx->model_width * app_ctx->model_height * app_ctx->model_channel);
    inputs[0].buf = (void *)rgb;

    ret = rknn_inputs_set(app_ctx->rknn_ctx, 1, inputs);
    if (ret < 0) {
        printf("arcface rknn_inputs_set fail! ret=%d\n", ret);
        return -1;
    }

    ret = rknn_run(app_ctx->rknn_ctx, nullptr);
    if (ret < 0) {
        printf("arcface rknn_run fail! ret=%d\n", ret);
        return -1;
    }

    outputs[0].index = 0;
    outputs[0].want_float = 1;
    ret = rknn_outputs_get(app_ctx->rknn_ctx, 1, outputs, NULL);
    if (ret < 0) {
        printf("arcface rknn_outputs_get fail! ret=%d\n", ret);
        return -1;
    }

    int dim = app_ctx->emb_dim;
    if (dim > out_emb_cap) dim = out_emb_cap;
    const float *src = (const float *)outputs[0].buf;
    double norm = 0.0;
    for (int i = 0; i < dim; ++i) {
        out_emb[i] = src[i];
        norm += (double)src[i] * (double)src[i];
    }
    rknn_outputs_release(app_ctx->rknn_ctx, 1, outputs);

    norm = sqrt(norm);
    if (norm < 1e-6) {
        return -1;
    }
    for (int i = 0; i < dim; ++i) {
        out_emb[i] = (float)(out_emb[i] / norm);
    }
    return dim;
}
