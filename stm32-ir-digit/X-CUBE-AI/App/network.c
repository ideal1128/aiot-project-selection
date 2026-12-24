/**
  ******************************************************************************
  * @file    network.c
  * @author  AST Embedded Analytics Research Platform
  * @date    2026-08-05T23:32:03+0800
  * @brief   AI Tool Automatic Code Generator for Embedded NN computing
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  ******************************************************************************
  */


#include "network.h"
#include "network_data.h"

#include "ai_platform.h"
#include "ai_platform_interface.h"
#include "ai_math_helpers.h"

#include "core_common.h"
#include "core_convert.h"

#include "layers.h"



#undef AI_NET_OBJ_INSTANCE
#define AI_NET_OBJ_INSTANCE g_network
 
#undef AI_NETWORK_MODEL_SIGNATURE
#define AI_NETWORK_MODEL_SIGNATURE     "0x3f3556e5c9d66c4b7023c43130bf25f4"

#ifndef AI_TOOLS_REVISION_ID
#define AI_TOOLS_REVISION_ID     ""
#endif

#undef AI_TOOLS_DATE_TIME
#define AI_TOOLS_DATE_TIME   "2026-08-05T23:32:03+0800"

#undef AI_TOOLS_COMPILE_TIME
#define AI_TOOLS_COMPILE_TIME    __DATE__ " " __TIME__

#undef AI_NETWORK_N_BATCHES
#define AI_NETWORK_N_BATCHES         (1)

static ai_ptr g_network_activations_map[1] = AI_C_ARRAY_INIT;
static ai_ptr g_network_weights_map[1] = AI_C_ARRAY_INIT;



/**  Array declarations section  **********************************************/
/* Array#0 */
AI_ARRAY_OBJ_DECLARE(
  input_output_array, AI_ARRAY_FORMAT_S8|AI_FMT_FLAG_IS_IO,
  NULL, NULL, 800, AI_STATIC)

/* Array#1 */
AI_ARRAY_OBJ_DECLARE(
  _features_features_2_Relu_output_0_output_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 12800, AI_STATIC)

/* Array#2 */
AI_ARRAY_OBJ_DECLARE(
  _features_features_6_Relu_output_0_pad_before_output_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 13056, AI_STATIC)

/* Array#3 */
AI_ARRAY_OBJ_DECLARE(
  _features_features_6_Relu_output_0_output_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 25600, AI_STATIC)

/* Array#4 */
AI_ARRAY_OBJ_DECLARE(
  _features_features_10_Relu_output_0_pad_before_output_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 26112, AI_STATIC)

/* Array#5 */
AI_ARRAY_OBJ_DECLARE(
  _features_features_10_Relu_output_0_output_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 25600, AI_STATIC)

/* Array#6 */
AI_ARRAY_OBJ_DECLARE(
  _fuse_fuse_2_Relu_output_0_output_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 3200, AI_STATIC)

/* Array#7 */
AI_ARRAY_OBJ_DECLARE(
  _classifier_classifier_0_GlobalAveragePool_output_0_output_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 32, AI_STATIC)

/* Array#8 */
AI_ARRAY_OBJ_DECLARE(
  _classifier_classifier_3_Relu_output_0_output_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 20, AI_STATIC)

/* Array#9 */
AI_ARRAY_OBJ_DECLARE(
  output_QuantizeLinear_Input_output_array, AI_ARRAY_FORMAT_S8|AI_FMT_FLAG_IS_IO,
  NULL, NULL, 11, AI_STATIC)

/* Array#10 */
AI_ARRAY_OBJ_DECLARE(
  _features_features_2_Relu_output_0_weights_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 80, AI_STATIC)

/* Array#11 */
AI_ARRAY_OBJ_DECLARE(
  _features_features_2_Relu_output_0_bias_array, AI_ARRAY_FORMAT_S32,
  NULL, NULL, 16, AI_STATIC)

/* Array#12 */
AI_ARRAY_OBJ_DECLARE(
  _features_features_6_Relu_output_0_weights_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 1536, AI_STATIC)

/* Array#13 */
AI_ARRAY_OBJ_DECLARE(
  _features_features_6_Relu_output_0_bias_array, AI_ARRAY_FORMAT_S32,
  NULL, NULL, 32, AI_STATIC)

/* Array#14 */
AI_ARRAY_OBJ_DECLARE(
  _features_features_10_Relu_output_0_weights_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 3072, AI_STATIC)

/* Array#15 */
AI_ARRAY_OBJ_DECLARE(
  _features_features_10_Relu_output_0_bias_array, AI_ARRAY_FORMAT_S32,
  NULL, NULL, 32, AI_STATIC)

/* Array#16 */
AI_ARRAY_OBJ_DECLARE(
  _fuse_fuse_2_Relu_output_0_weights_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 8192, AI_STATIC)

/* Array#17 */
AI_ARRAY_OBJ_DECLARE(
  _fuse_fuse_2_Relu_output_0_bias_array, AI_ARRAY_FORMAT_S32,
  NULL, NULL, 32, AI_STATIC)

/* Array#18 */
AI_ARRAY_OBJ_DECLARE(
  _classifier_classifier_3_Relu_output_0_weights_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 640, AI_STATIC)

/* Array#19 */
AI_ARRAY_OBJ_DECLARE(
  _classifier_classifier_3_Relu_output_0_bias_array, AI_ARRAY_FORMAT_S32,
  NULL, NULL, 20, AI_STATIC)

/* Array#20 */
AI_ARRAY_OBJ_DECLARE(
  output_QuantizeLinear_Input_weights_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 220, AI_STATIC)

/* Array#21 */
AI_ARRAY_OBJ_DECLARE(
  output_QuantizeLinear_Input_bias_array, AI_ARRAY_FORMAT_S32,
  NULL, NULL, 11, AI_STATIC)

/* Array#22 */
AI_ARRAY_OBJ_DECLARE(
  _features_features_2_Relu_output_0_scratch0_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 404, AI_STATIC)

/* Array#23 */
AI_ARRAY_OBJ_DECLARE(
  _features_features_6_Relu_output_0_scratch0_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 3712, AI_STATIC)

/* Array#24 */
AI_ARRAY_OBJ_DECLARE(
  _features_features_10_Relu_output_0_scratch0_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 5952, AI_STATIC)

/* Array#25 */
AI_ARRAY_OBJ_DECLARE(
  _fuse_fuse_2_Relu_output_0_scratch0_array, AI_ARRAY_FORMAT_S8,
  NULL, NULL, 6592, AI_STATIC)

/* Array#26 */
AI_ARRAY_OBJ_DECLARE(
  _classifier_classifier_3_Relu_output_0_scratch0_array, AI_ARRAY_FORMAT_S16,
  NULL, NULL, 132, AI_STATIC)

/* Array#27 */
AI_ARRAY_OBJ_DECLARE(
  output_QuantizeLinear_Input_scratch0_array, AI_ARRAY_FORMAT_S16,
  NULL, NULL, 75, AI_STATIC)

/**  Array metadata declarations section  *************************************/
/* Int quant #0 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(_classifier_classifier_0_GlobalAveragePool_output_0_output_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 1,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.012024146504700184f),
    AI_PACK_INTQ_ZP(-128)))

/* Int quant #1 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(_classifier_classifier_3_Relu_output_0_output_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 1,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.009608971886336803f),
    AI_PACK_INTQ_ZP(-128)))

/* Int quant #2 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(_classifier_classifier_3_Relu_output_0_weights_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 20,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.00461020739749074f, 0.005417610984295607f, 0.005070569925010204f, 0.0049679819494485855f, 0.004645146429538727f, 6.652832780673634e-06f, 0.005352355539798737f, 0.005173489451408386f, 0.004867858719080687f, 0.005299143958836794f, 0.0049423412419855595f, 0.005532440263777971f, 0.00456656189635396f, 0.004509789869189262f, 0.006370971444994211f, 0.005431537050753832f, 0.005319756921380758f, 0.004583539441227913f, 0.006144465412944555f, 0.006355012767016888f),
    AI_PACK_INTQ_ZP(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))

/* Int quant #3 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(_features_features_10_Relu_output_0_output_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 1,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.021351438015699387f),
    AI_PACK_INTQ_ZP(-128)))

/* Int quant #4 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(_features_features_10_Relu_output_0_pad_before_output_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 1,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.01882931962609291f),
    AI_PACK_INTQ_ZP(-128)))

/* Int quant #5 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(_features_features_10_Relu_output_0_weights_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 32,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.005162857007235289f, 0.003346453420817852f, 0.0028243493288755417f, 0.0031977768521755934f, 0.0042268261313438416f, 0.002481698291376233f, 0.0033297776244580746f, 0.0038741654716432095f, 0.0032841921783983707f, 0.0023882263340055943f, 0.005247730761766434f, 0.0037310724146664143f, 0.0040948716923594475f, 0.003794720396399498f, 0.0025500673800706863f, 0.003258361481130123f, 0.0034112853463739157f, 0.0026259610895067453f, 0.002640744671225548f, 0.0038017609622329473f, 0.006452223286032677f, 0.002836073748767376f, 0.0033807207364588976f, 0.002404134487733245f, 0.0034627746790647507f, 0.0035298599395900965f, 0.003166218288242817f, 0.0028009717352688313f, 0.003639831440523267f, 0.003347906982526183f, 0.005239007528871298f, 0.003342671785503626f),
    AI_PACK_INTQ_ZP(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))

/* Int quant #6 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(_features_features_2_Relu_output_0_output_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 1,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.025178881362080574f),
    AI_PACK_INTQ_ZP(-128)))

/* Int quant #7 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(_features_features_2_Relu_output_0_weights_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 16,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.023190731182694435f, 0.020977649837732315f, 0.019804319366812706f, 0.019298814237117767f, 0.016291163861751556f, 0.0202401764690876f, 0.013740601018071175f, 0.016364537179470062f, 0.019467459991574287f, 0.01558057963848114f, 0.025309523567557335f, 0.01787806674838066f, 0.026705008000135422f, 0.030239004641771317f, 0.023678814992308617f, 0.011969121173024178f),
    AI_PACK_INTQ_ZP(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))

/* Int quant #8 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(_features_features_6_Relu_output_0_output_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 1,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.01882931962609291f),
    AI_PACK_INTQ_ZP(-128)))

/* Int quant #9 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(_features_features_6_Relu_output_0_pad_before_output_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 1,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.025178881362080574f),
    AI_PACK_INTQ_ZP(-128)))

/* Int quant #10 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(_features_features_6_Relu_output_0_weights_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 32,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.003589018015190959f, 0.00577875692397356f, 0.003830689238384366f, 0.0042821797542274f, 0.005098300985991955f, 0.004256234038621187f, 0.003553265705704689f, 0.00218400196172297f, 0.00370425614528358f, 0.0016366668278351426f, 0.002700255485251546f, 0.0057745203375816345f, 0.0032433290034532547f, 0.0034978187177330256f, 0.0035508647561073303f, 0.004142786376178265f, 0.003007822670042515f, 0.003319687210023403f, 0.002472286345437169f, 0.00214927620254457f, 0.00267881341278553f, 0.0033560895826667547f, 0.0013184298295527697f, 0.004726529121398926f, 0.0024845406878739595f, 0.0033696817699819803f, 0.001910031889565289f, 0.0032527281437069178f, 0.0028234252240508795f, 0.002228724304586649f, 0.009247386828064919f, 0.004870824050158262f),
    AI_PACK_INTQ_ZP(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))

/* Int quant #11 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(_fuse_fuse_2_Relu_output_0_output_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 1,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.04492656886577606f),
    AI_PACK_INTQ_ZP(-128)))

/* Int quant #12 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(_fuse_fuse_2_Relu_output_0_weights_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 32,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.00905904732644558f, 0.011707239784300327f, 0.015636321157217026f, 0.00787310115993023f, 0.011306756176054478f, 0.011550952680408955f, 0.009123658761382103f, 0.015398127026855946f, 0.009851175360381603f, 0.008861378766596317f, 0.012986823916435242f, 0.013112782500684261f, 0.01077660359442234f, 0.00788700021803379f, 0.008476965129375458f, 0.011369100771844387f, 0.011039027944207191f, 0.010776069946587086f, 0.013462357223033905f, 0.011799938976764679f, 0.011261608451604843f, 0.015189999714493752f, 0.012176052667200565f, 0.012699938379228115f, 0.011739717796444893f, 0.00984959863126278f, 0.012220246717333794f, 0.007567696273326874f, 0.009230728261172771f, 0.009130498394370079f, 0.011436587199568748f, 0.009939292445778847f),
    AI_PACK_INTQ_ZP(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))

/* Int quant #13 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(input_output_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 1,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.003921568859368563f),
    AI_PACK_INTQ_ZP(-128)))

/* Int quant #14 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(output_QuantizeLinear_Input_output_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 1,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.04226389899849892f),
    AI_PACK_INTQ_ZP(30)))

/* Int quant #15 */
AI_INTQ_INFO_LIST_OBJ_DECLARE(output_QuantizeLinear_Input_weights_array_intq, AI_STATIC_CONST,
  AI_BUFFER_META_FLAG_SCALE_FLOAT|AI_BUFFER_META_FLAG_ZEROPOINT_S8, 11,
  AI_PACK_INTQ_INFO(
    AI_PACK_INTQ_SCALE(0.0070241098292171955f, 0.006425103172659874f, 0.007301031611859798f, 0.007239550817757845f, 0.0078124431893229485f, 0.007328375708311796f, 0.006810374092310667f, 0.0060564070008695126f, 0.006491593550890684f, 0.008248068392276764f, 0.005962551571428776f),
    AI_PACK_INTQ_ZP(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))

/**  Tensor declarations section  *********************************************/
/* Tensor #0 */
AI_TENSOR_OBJ_DECLARE(
  _classifier_classifier_0_GlobalAveragePool_output_0_output, AI_STATIC,
  0, 0x1,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 1, 1, 32, 32),
  1, &_classifier_classifier_0_GlobalAveragePool_output_0_output_array, &_classifier_classifier_0_GlobalAveragePool_output_0_output_array_intq)

/* Tensor #1 */
AI_TENSOR_OBJ_DECLARE(
  _classifier_classifier_3_Relu_output_0_bias, AI_STATIC,
  1, 0x0,
  AI_SHAPE_INIT(4, 1, 20, 1, 1), AI_STRIDE_INIT(4, 4, 4, 80, 80),
  1, &_classifier_classifier_3_Relu_output_0_bias_array, NULL)

/* Tensor #2 */
AI_TENSOR_OBJ_DECLARE(
  _classifier_classifier_3_Relu_output_0_output, AI_STATIC,
  2, 0x1,
  AI_SHAPE_INIT(4, 1, 20, 1, 1), AI_STRIDE_INIT(4, 1, 1, 20, 20),
  1, &_classifier_classifier_3_Relu_output_0_output_array, &_classifier_classifier_3_Relu_output_0_output_array_intq)

/* Tensor #3 */
AI_TENSOR_OBJ_DECLARE(
  _classifier_classifier_3_Relu_output_0_scratch0, AI_STATIC,
  3, 0x0,
  AI_SHAPE_INIT(4, 1, 132, 1, 1), AI_STRIDE_INIT(4, 2, 2, 264, 264),
  1, &_classifier_classifier_3_Relu_output_0_scratch0_array, NULL)

/* Tensor #4 */
AI_TENSOR_OBJ_DECLARE(
  _classifier_classifier_3_Relu_output_0_weights, AI_STATIC,
  4, 0x1,
  AI_SHAPE_INIT(4, 32, 20, 1, 1), AI_STRIDE_INIT(4, 1, 32, 640, 640),
  1, &_classifier_classifier_3_Relu_output_0_weights_array, &_classifier_classifier_3_Relu_output_0_weights_array_intq)

/* Tensor #5 */
AI_TENSOR_OBJ_DECLARE(
  _features_features_10_Relu_output_0_bias, AI_STATIC,
  5, 0x0,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 4, 4, 128, 128),
  1, &_features_features_10_Relu_output_0_bias_array, NULL)

/* Tensor #6 */
AI_TENSOR_OBJ_DECLARE(
  _features_features_10_Relu_output_0_output, AI_STATIC,
  6, 0x1,
  AI_SHAPE_INIT(4, 1, 32, 8, 100), AI_STRIDE_INIT(4, 1, 1, 32, 256),
  1, &_features_features_10_Relu_output_0_output_array, &_features_features_10_Relu_output_0_output_array_intq)

/* Tensor #7 */
AI_TENSOR_OBJ_DECLARE(
  _features_features_10_Relu_output_0_pad_before_output, AI_STATIC,
  7, 0x1,
  AI_SHAPE_INIT(4, 1, 32, 8, 102), AI_STRIDE_INIT(4, 1, 1, 32, 256),
  1, &_features_features_10_Relu_output_0_pad_before_output_array, &_features_features_10_Relu_output_0_pad_before_output_array_intq)

/* Tensor #8 */
AI_TENSOR_OBJ_DECLARE(
  _features_features_10_Relu_output_0_scratch0, AI_STATIC,
  8, 0x0,
  AI_SHAPE_INIT(4, 1, 5952, 1, 1), AI_STRIDE_INIT(4, 1, 1, 5952, 5952),
  1, &_features_features_10_Relu_output_0_scratch0_array, NULL)

/* Tensor #9 */
AI_TENSOR_OBJ_DECLARE(
  _features_features_10_Relu_output_0_weights, AI_STATIC,
  9, 0x1,
  AI_SHAPE_INIT(4, 32, 1, 3, 32), AI_STRIDE_INIT(4, 1, 32, 1024, 1024),
  1, &_features_features_10_Relu_output_0_weights_array, &_features_features_10_Relu_output_0_weights_array_intq)

/* Tensor #10 */
AI_TENSOR_OBJ_DECLARE(
  _features_features_2_Relu_output_0_bias, AI_STATIC,
  10, 0x0,
  AI_SHAPE_INIT(4, 1, 16, 1, 1), AI_STRIDE_INIT(4, 4, 4, 64, 64),
  1, &_features_features_2_Relu_output_0_bias_array, NULL)

/* Tensor #11 */
AI_TENSOR_OBJ_DECLARE(
  _features_features_2_Relu_output_0_output, AI_STATIC,
  11, 0x1,
  AI_SHAPE_INIT(4, 1, 16, 8, 100), AI_STRIDE_INIT(4, 1, 1, 16, 128),
  1, &_features_features_2_Relu_output_0_output_array, &_features_features_2_Relu_output_0_output_array_intq)

/* Tensor #12 */
AI_TENSOR_OBJ_DECLARE(
  _features_features_2_Relu_output_0_scratch0, AI_STATIC,
  12, 0x0,
  AI_SHAPE_INIT(4, 1, 404, 1, 1), AI_STRIDE_INIT(4, 1, 1, 404, 404),
  1, &_features_features_2_Relu_output_0_scratch0_array, NULL)

/* Tensor #13 */
AI_TENSOR_OBJ_DECLARE(
  _features_features_2_Relu_output_0_weights, AI_STATIC,
  13, 0x1,
  AI_SHAPE_INIT(4, 1, 1, 5, 16), AI_STRIDE_INIT(4, 1, 1, 16, 16),
  1, &_features_features_2_Relu_output_0_weights_array, &_features_features_2_Relu_output_0_weights_array_intq)

/* Tensor #14 */
AI_TENSOR_OBJ_DECLARE(
  _features_features_6_Relu_output_0_bias, AI_STATIC,
  14, 0x0,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 4, 4, 128, 128),
  1, &_features_features_6_Relu_output_0_bias_array, NULL)

/* Tensor #15 */
AI_TENSOR_OBJ_DECLARE(
  _features_features_6_Relu_output_0_output, AI_STATIC,
  15, 0x1,
  AI_SHAPE_INIT(4, 1, 32, 8, 100), AI_STRIDE_INIT(4, 1, 1, 32, 256),
  1, &_features_features_6_Relu_output_0_output_array, &_features_features_6_Relu_output_0_output_array_intq)

/* Tensor #16 */
AI_TENSOR_OBJ_DECLARE(
  _features_features_6_Relu_output_0_pad_before_output, AI_STATIC,
  16, 0x1,
  AI_SHAPE_INIT(4, 1, 16, 8, 102), AI_STRIDE_INIT(4, 1, 1, 16, 128),
  1, &_features_features_6_Relu_output_0_pad_before_output_array, &_features_features_6_Relu_output_0_pad_before_output_array_intq)

/* Tensor #17 */
AI_TENSOR_OBJ_DECLARE(
  _features_features_6_Relu_output_0_scratch0, AI_STATIC,
  17, 0x0,
  AI_SHAPE_INIT(4, 1, 3712, 1, 1), AI_STRIDE_INIT(4, 1, 1, 3712, 3712),
  1, &_features_features_6_Relu_output_0_scratch0_array, NULL)

/* Tensor #18 */
AI_TENSOR_OBJ_DECLARE(
  _features_features_6_Relu_output_0_weights, AI_STATIC,
  18, 0x1,
  AI_SHAPE_INIT(4, 16, 1, 3, 32), AI_STRIDE_INIT(4, 1, 16, 512, 512),
  1, &_features_features_6_Relu_output_0_weights_array, &_features_features_6_Relu_output_0_weights_array_intq)

/* Tensor #19 */
AI_TENSOR_OBJ_DECLARE(
  _fuse_fuse_2_Relu_output_0_bias, AI_STATIC,
  19, 0x0,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 4, 4, 128, 128),
  1, &_fuse_fuse_2_Relu_output_0_bias_array, NULL)

/* Tensor #20 */
AI_TENSOR_OBJ_DECLARE(
  _fuse_fuse_2_Relu_output_0_output, AI_STATIC,
  20, 0x1,
  AI_SHAPE_INIT(4, 1, 32, 1, 100), AI_STRIDE_INIT(4, 1, 1, 32, 32),
  1, &_fuse_fuse_2_Relu_output_0_output_array, &_fuse_fuse_2_Relu_output_0_output_array_intq)

/* Tensor #21 */
AI_TENSOR_OBJ_DECLARE(
  _fuse_fuse_2_Relu_output_0_scratch0, AI_STATIC,
  21, 0x0,
  AI_SHAPE_INIT(4, 1, 6592, 1, 1), AI_STRIDE_INIT(4, 1, 1, 6592, 6592),
  1, &_fuse_fuse_2_Relu_output_0_scratch0_array, NULL)

/* Tensor #22 */
AI_TENSOR_OBJ_DECLARE(
  _fuse_fuse_2_Relu_output_0_weights, AI_STATIC,
  22, 0x1,
  AI_SHAPE_INIT(4, 32, 8, 1, 32), AI_STRIDE_INIT(4, 1, 32, 1024, 8192),
  1, &_fuse_fuse_2_Relu_output_0_weights_array, &_fuse_fuse_2_Relu_output_0_weights_array_intq)

/* Tensor #23 */
AI_TENSOR_OBJ_DECLARE(
  input_output, AI_STATIC,
  23, 0x1,
  AI_SHAPE_INIT(4, 1, 1, 8, 100), AI_STRIDE_INIT(4, 1, 1, 1, 8),
  1, &input_output_array, &input_output_array_intq)

/* Tensor #24 */
AI_TENSOR_OBJ_DECLARE(
  output_QuantizeLinear_Input_bias, AI_STATIC,
  24, 0x0,
  AI_SHAPE_INIT(4, 1, 11, 1, 1), AI_STRIDE_INIT(4, 4, 4, 44, 44),
  1, &output_QuantizeLinear_Input_bias_array, NULL)

/* Tensor #25 */
AI_TENSOR_OBJ_DECLARE(
  output_QuantizeLinear_Input_output, AI_STATIC,
  25, 0x1,
  AI_SHAPE_INIT(4, 1, 11, 1, 1), AI_STRIDE_INIT(4, 1, 1, 11, 11),
  1, &output_QuantizeLinear_Input_output_array, &output_QuantizeLinear_Input_output_array_intq)

/* Tensor #26 */
AI_TENSOR_OBJ_DECLARE(
  output_QuantizeLinear_Input_scratch0, AI_STATIC,
  26, 0x0,
  AI_SHAPE_INIT(4, 1, 75, 1, 1), AI_STRIDE_INIT(4, 2, 2, 150, 150),
  1, &output_QuantizeLinear_Input_scratch0_array, NULL)

/* Tensor #27 */
AI_TENSOR_OBJ_DECLARE(
  output_QuantizeLinear_Input_weights, AI_STATIC,
  27, 0x1,
  AI_SHAPE_INIT(4, 20, 11, 1, 1), AI_STRIDE_INIT(4, 1, 20, 220, 220),
  1, &output_QuantizeLinear_Input_weights_array, &output_QuantizeLinear_Input_weights_array_intq)



/**  Layer declarations section  **********************************************/


AI_TENSOR_CHAIN_OBJ_DECLARE(
  output_QuantizeLinear_Input_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_classifier_classifier_3_Relu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &output_QuantizeLinear_Input_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &output_QuantizeLinear_Input_weights, &output_QuantizeLinear_Input_bias),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &output_QuantizeLinear_Input_scratch0)
)

AI_LAYER_OBJ_DECLARE(
  output_QuantizeLinear_Input_layer, 36,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense_integer_SSSA_ch,
  &output_QuantizeLinear_Input_chain,
  NULL, &output_QuantizeLinear_Input_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _classifier_classifier_3_Relu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_classifier_classifier_0_GlobalAveragePool_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_classifier_classifier_3_Relu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_classifier_classifier_3_Relu_output_0_weights, &_classifier_classifier_3_Relu_output_0_bias),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_classifier_classifier_3_Relu_output_0_scratch0)
)

AI_LAYER_OBJ_DECLARE(
  _classifier_classifier_3_Relu_output_0_layer, 33,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense_integer_SSSA_ch,
  &_classifier_classifier_3_Relu_output_0_chain,
  NULL, &output_QuantizeLinear_Input_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _classifier_classifier_0_GlobalAveragePool_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_fuse_fuse_2_Relu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_classifier_classifier_0_GlobalAveragePool_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _classifier_classifier_0_GlobalAveragePool_output_0_layer, 27,
  POOL_TYPE, 0x0, NULL,
  pool, forward_ap_integer_INT8,
  &_classifier_classifier_0_GlobalAveragePool_output_0_chain,
  NULL, &_classifier_classifier_3_Relu_output_0_layer, AI_STATIC, 
  .pool_size = AI_SHAPE_2D_INIT(1, 100), 
  .pool_stride = AI_SHAPE_2D_INIT(1, 100), 
  .pool_pad = AI_SHAPE_INIT(4, 0, 0, 0, 0), 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _fuse_fuse_2_Relu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_features_features_10_Relu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_fuse_fuse_2_Relu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 3, &_fuse_fuse_2_Relu_output_0_weights, &_fuse_fuse_2_Relu_output_0_bias, NULL),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_fuse_fuse_2_Relu_output_0_scratch0)
)

AI_LAYER_OBJ_DECLARE(
  _fuse_fuse_2_Relu_output_0_layer, 24,
  CONV2D_TYPE, 0x0, NULL,
  conv2d, forward_conv2d_deep_sssa8_ch,
  &_fuse_fuse_2_Relu_output_0_chain,
  NULL, &_classifier_classifier_0_GlobalAveragePool_output_0_layer, AI_STATIC, 
  .groups = 1, 
  .filter_stride = AI_SHAPE_2D_INIT(1, 1), 
  .dilation = AI_SHAPE_2D_INIT(1, 1), 
  .filter_pad = AI_SHAPE_INIT(4, 0, 0, 0, 0), 
  .in_ch_format = AI_LAYER_FORMAT_CHANNEL_LAST_VALID, 
  .out_ch_format = AI_LAYER_FORMAT_CHANNEL_LAST_VALID, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _features_features_10_Relu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_features_features_10_Relu_output_0_pad_before_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_features_features_10_Relu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 3, &_features_features_10_Relu_output_0_weights, &_features_features_10_Relu_output_0_bias, NULL),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_features_features_10_Relu_output_0_scratch0)
)

AI_LAYER_OBJ_DECLARE(
  _features_features_10_Relu_output_0_layer, 21,
  CONV2D_TYPE, 0x0, NULL,
  conv2d, forward_conv2d_deep_sssa8_ch,
  &_features_features_10_Relu_output_0_chain,
  NULL, &_fuse_fuse_2_Relu_output_0_layer, AI_STATIC, 
  .groups = 1, 
  .filter_stride = AI_SHAPE_2D_INIT(1, 1), 
  .dilation = AI_SHAPE_2D_INIT(1, 1), 
  .filter_pad = AI_SHAPE_INIT(4, 0, 0, 0, 0), 
  .in_ch_format = AI_LAYER_FORMAT_CHANNEL_LAST_VALID, 
  .out_ch_format = AI_LAYER_FORMAT_CHANNEL_LAST_VALID, 
)


AI_STATIC_CONST ai_i8 _features_features_10_Relu_output_0_pad_before_value_data[] = { -128 };
AI_ARRAY_OBJ_DECLARE(
    _features_features_10_Relu_output_0_pad_before_value, AI_ARRAY_FORMAT_S8,
    _features_features_10_Relu_output_0_pad_before_value_data, _features_features_10_Relu_output_0_pad_before_value_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _features_features_10_Relu_output_0_pad_before_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_features_features_6_Relu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_features_features_10_Relu_output_0_pad_before_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _features_features_10_Relu_output_0_pad_before_layer, 21,
  PAD_TYPE, 0x0, NULL,
  pad, forward_pad,
  &_features_features_10_Relu_output_0_pad_before_chain,
  NULL, &_features_features_10_Relu_output_0_layer, AI_STATIC, 
  .value = &_features_features_10_Relu_output_0_pad_before_value, 
  .mode = AI_PAD_CONSTANT, 
  .pads = AI_SHAPE_INIT(4, 1, 0, 1, 0), 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _features_features_6_Relu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_features_features_6_Relu_output_0_pad_before_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_features_features_6_Relu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 3, &_features_features_6_Relu_output_0_weights, &_features_features_6_Relu_output_0_bias, NULL),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_features_features_6_Relu_output_0_scratch0)
)

AI_LAYER_OBJ_DECLARE(
  _features_features_6_Relu_output_0_layer, 18,
  CONV2D_TYPE, 0x0, NULL,
  conv2d, forward_conv2d_deep_sssa8_ch,
  &_features_features_6_Relu_output_0_chain,
  NULL, &_features_features_10_Relu_output_0_pad_before_layer, AI_STATIC, 
  .groups = 1, 
  .filter_stride = AI_SHAPE_2D_INIT(1, 1), 
  .dilation = AI_SHAPE_2D_INIT(1, 1), 
  .filter_pad = AI_SHAPE_INIT(4, 0, 0, 0, 0), 
  .in_ch_format = AI_LAYER_FORMAT_CHANNEL_LAST_VALID, 
  .out_ch_format = AI_LAYER_FORMAT_CHANNEL_LAST_VALID, 
)


AI_STATIC_CONST ai_i8 _features_features_6_Relu_output_0_pad_before_value_data[] = { -128 };
AI_ARRAY_OBJ_DECLARE(
    _features_features_6_Relu_output_0_pad_before_value, AI_ARRAY_FORMAT_S8,
    _features_features_6_Relu_output_0_pad_before_value_data, _features_features_6_Relu_output_0_pad_before_value_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _features_features_6_Relu_output_0_pad_before_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_features_features_2_Relu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_features_features_6_Relu_output_0_pad_before_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _features_features_6_Relu_output_0_pad_before_layer, 18,
  PAD_TYPE, 0x0, NULL,
  pad, forward_pad,
  &_features_features_6_Relu_output_0_pad_before_chain,
  NULL, &_features_features_6_Relu_output_0_layer, AI_STATIC, 
  .value = &_features_features_6_Relu_output_0_pad_before_value, 
  .mode = AI_PAD_CONSTANT, 
  .pads = AI_SHAPE_INIT(4, 1, 0, 1, 0), 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _features_features_2_Relu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &input_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_features_features_2_Relu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 3, &_features_features_2_Relu_output_0_weights, &_features_features_2_Relu_output_0_bias, NULL),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_features_features_2_Relu_output_0_scratch0)
)

AI_LAYER_OBJ_DECLARE(
  _features_features_2_Relu_output_0_layer, 15,
  CONV2D_TYPE, 0x0, NULL,
  conv2d, forward_conv2d_sssa8_ch,
  &_features_features_2_Relu_output_0_chain,
  NULL, &_features_features_6_Relu_output_0_pad_before_layer, AI_STATIC, 
  .groups = 1, 
  .filter_stride = AI_SHAPE_2D_INIT(1, 1), 
  .dilation = AI_SHAPE_2D_INIT(1, 1), 
  .filter_pad = AI_SHAPE_INIT(4, 2, 0, 2, 0), 
  .in_ch_format = AI_LAYER_FORMAT_CHANNEL_LAST_SAME, 
  .out_ch_format = AI_LAYER_FORMAT_CHANNEL_LAST_VALID, 
)


#if (AI_TOOLS_API_VERSION < AI_TOOLS_API_VERSION_1_5)

AI_NETWORK_OBJ_DECLARE(
  AI_NET_OBJ_INSTANCE, AI_STATIC,
  AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
    AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 14312, 1, 1),
    14312, NULL, NULL),
  AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
    AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 57664, 1, 1),
    57664, NULL, NULL),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_NETWORK_IN_NUM, &input_output),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_NETWORK_OUT_NUM, &output_QuantizeLinear_Input_output),
  &_features_features_2_Relu_output_0_layer, 0xe0c07231, NULL)

#else

AI_NETWORK_OBJ_DECLARE(
  AI_NET_OBJ_INSTANCE, AI_STATIC,
  AI_BUFFER_ARRAY_OBJ_INIT_STATIC(
  	AI_FLAG_NONE, 1,
    AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
      AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 14312, 1, 1),
      14312, NULL, NULL)
  ),
  AI_BUFFER_ARRAY_OBJ_INIT_STATIC(
  	AI_FLAG_NONE, 1,
    AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
      AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 57664, 1, 1),
      57664, NULL, NULL)
  ),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_NETWORK_IN_NUM, &input_output),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_NETWORK_OUT_NUM, &output_QuantizeLinear_Input_output),
  &_features_features_2_Relu_output_0_layer, 0xe0c07231, NULL)

#endif	/*(AI_TOOLS_API_VERSION < AI_TOOLS_API_VERSION_1_5)*/



/******************************************************************************/
AI_DECLARE_STATIC
ai_bool network_configure_activations(
  ai_network* net_ctx, const ai_network_params* params)
{
  AI_ASSERT(net_ctx)

  if (ai_platform_get_activations_map(g_network_activations_map, 1, params)) {
    /* Updating activations (byte) offsets */
    
    input_output_array.data = AI_PTR(g_network_activations_map[0] + 18060);
    input_output_array.data_start = AI_PTR(g_network_activations_map[0] + 18060);
    _features_features_2_Relu_output_0_scratch0_array.data = AI_PTR(g_network_activations_map[0] + 18860);
    _features_features_2_Relu_output_0_scratch0_array.data_start = AI_PTR(g_network_activations_map[0] + 18860);
    _features_features_2_Relu_output_0_output_array.data = AI_PTR(g_network_activations_map[0] + 19264);
    _features_features_2_Relu_output_0_output_array.data_start = AI_PTR(g_network_activations_map[0] + 19264);
    _features_features_6_Relu_output_0_pad_before_output_array.data = AI_PTR(g_network_activations_map[0] + 19008);
    _features_features_6_Relu_output_0_pad_before_output_array.data_start = AI_PTR(g_network_activations_map[0] + 19008);
    _features_features_6_Relu_output_0_scratch0_array.data = AI_PTR(g_network_activations_map[0] + 15296);
    _features_features_6_Relu_output_0_scratch0_array.data_start = AI_PTR(g_network_activations_map[0] + 15296);
    _features_features_6_Relu_output_0_output_array.data = AI_PTR(g_network_activations_map[0] + 32064);
    _features_features_6_Relu_output_0_output_array.data_start = AI_PTR(g_network_activations_map[0] + 32064);
    _features_features_10_Relu_output_0_pad_before_output_array.data = AI_PTR(g_network_activations_map[0] + 31552);
    _features_features_10_Relu_output_0_pad_before_output_array.data_start = AI_PTR(g_network_activations_map[0] + 31552);
    _features_features_10_Relu_output_0_scratch0_array.data = AI_PTR(g_network_activations_map[0] + 25600);
    _features_features_10_Relu_output_0_scratch0_array.data_start = AI_PTR(g_network_activations_map[0] + 25600);
    _features_features_10_Relu_output_0_output_array.data = AI_PTR(g_network_activations_map[0] + 0);
    _features_features_10_Relu_output_0_output_array.data_start = AI_PTR(g_network_activations_map[0] + 0);
    _fuse_fuse_2_Relu_output_0_scratch0_array.data = AI_PTR(g_network_activations_map[0] + 25600);
    _fuse_fuse_2_Relu_output_0_scratch0_array.data_start = AI_PTR(g_network_activations_map[0] + 25600);
    _fuse_fuse_2_Relu_output_0_output_array.data = AI_PTR(g_network_activations_map[0] + 32192);
    _fuse_fuse_2_Relu_output_0_output_array.data_start = AI_PTR(g_network_activations_map[0] + 32192);
    _classifier_classifier_0_GlobalAveragePool_output_0_output_array.data = AI_PTR(g_network_activations_map[0] + 0);
    _classifier_classifier_0_GlobalAveragePool_output_0_output_array.data_start = AI_PTR(g_network_activations_map[0] + 0);
    _classifier_classifier_3_Relu_output_0_scratch0_array.data = AI_PTR(g_network_activations_map[0] + 32);
    _classifier_classifier_3_Relu_output_0_scratch0_array.data_start = AI_PTR(g_network_activations_map[0] + 32);
    _classifier_classifier_3_Relu_output_0_output_array.data = AI_PTR(g_network_activations_map[0] + 296);
    _classifier_classifier_3_Relu_output_0_output_array.data_start = AI_PTR(g_network_activations_map[0] + 296);
    output_QuantizeLinear_Input_scratch0_array.data = AI_PTR(g_network_activations_map[0] + 0);
    output_QuantizeLinear_Input_scratch0_array.data_start = AI_PTR(g_network_activations_map[0] + 0);
    output_QuantizeLinear_Input_output_array.data = AI_PTR(g_network_activations_map[0] + 152);
    output_QuantizeLinear_Input_output_array.data_start = AI_PTR(g_network_activations_map[0] + 152);
    return true;
  }
  AI_ERROR_TRAP(net_ctx, INIT_FAILED, NETWORK_ACTIVATIONS);
  return false;
}




/******************************************************************************/
AI_DECLARE_STATIC
ai_bool network_configure_weights(
  ai_network* net_ctx, const ai_network_params* params)
{
  AI_ASSERT(net_ctx)

  if (ai_platform_get_weights_map(g_network_weights_map, 1, params)) {
    /* Updating weights (byte) offsets */
    
    _features_features_2_Relu_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _features_features_2_Relu_output_0_weights_array.data = AI_PTR(g_network_weights_map[0] + 0);
    _features_features_2_Relu_output_0_weights_array.data_start = AI_PTR(g_network_weights_map[0] + 0);
    _features_features_2_Relu_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _features_features_2_Relu_output_0_bias_array.data = AI_PTR(g_network_weights_map[0] + 80);
    _features_features_2_Relu_output_0_bias_array.data_start = AI_PTR(g_network_weights_map[0] + 80);
    _features_features_6_Relu_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _features_features_6_Relu_output_0_weights_array.data = AI_PTR(g_network_weights_map[0] + 144);
    _features_features_6_Relu_output_0_weights_array.data_start = AI_PTR(g_network_weights_map[0] + 144);
    _features_features_6_Relu_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _features_features_6_Relu_output_0_bias_array.data = AI_PTR(g_network_weights_map[0] + 1680);
    _features_features_6_Relu_output_0_bias_array.data_start = AI_PTR(g_network_weights_map[0] + 1680);
    _features_features_10_Relu_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _features_features_10_Relu_output_0_weights_array.data = AI_PTR(g_network_weights_map[0] + 1808);
    _features_features_10_Relu_output_0_weights_array.data_start = AI_PTR(g_network_weights_map[0] + 1808);
    _features_features_10_Relu_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _features_features_10_Relu_output_0_bias_array.data = AI_PTR(g_network_weights_map[0] + 4880);
    _features_features_10_Relu_output_0_bias_array.data_start = AI_PTR(g_network_weights_map[0] + 4880);
    _fuse_fuse_2_Relu_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _fuse_fuse_2_Relu_output_0_weights_array.data = AI_PTR(g_network_weights_map[0] + 5008);
    _fuse_fuse_2_Relu_output_0_weights_array.data_start = AI_PTR(g_network_weights_map[0] + 5008);
    _fuse_fuse_2_Relu_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _fuse_fuse_2_Relu_output_0_bias_array.data = AI_PTR(g_network_weights_map[0] + 13200);
    _fuse_fuse_2_Relu_output_0_bias_array.data_start = AI_PTR(g_network_weights_map[0] + 13200);
    _classifier_classifier_3_Relu_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _classifier_classifier_3_Relu_output_0_weights_array.data = AI_PTR(g_network_weights_map[0] + 13328);
    _classifier_classifier_3_Relu_output_0_weights_array.data_start = AI_PTR(g_network_weights_map[0] + 13328);
    _classifier_classifier_3_Relu_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _classifier_classifier_3_Relu_output_0_bias_array.data = AI_PTR(g_network_weights_map[0] + 13968);
    _classifier_classifier_3_Relu_output_0_bias_array.data_start = AI_PTR(g_network_weights_map[0] + 13968);
    output_QuantizeLinear_Input_weights_array.format |= AI_FMT_FLAG_CONST;
    output_QuantizeLinear_Input_weights_array.data = AI_PTR(g_network_weights_map[0] + 14048);
    output_QuantizeLinear_Input_weights_array.data_start = AI_PTR(g_network_weights_map[0] + 14048);
    output_QuantizeLinear_Input_bias_array.format |= AI_FMT_FLAG_CONST;
    output_QuantizeLinear_Input_bias_array.data = AI_PTR(g_network_weights_map[0] + 14268);
    output_QuantizeLinear_Input_bias_array.data_start = AI_PTR(g_network_weights_map[0] + 14268);
    return true;
  }
  AI_ERROR_TRAP(net_ctx, INIT_FAILED, NETWORK_WEIGHTS);
  return false;
}


/**  PUBLIC APIs SECTION  *****************************************************/



AI_DEPRECATED
AI_API_ENTRY
ai_bool ai_network_get_info(
  ai_handle network, ai_network_report* report)
{
  ai_network* net_ctx = AI_NETWORK_ACQUIRE_CTX(network);

  if (report && net_ctx)
  {
    ai_network_report r = {
      .model_name        = AI_NETWORK_MODEL_NAME,
      .model_signature   = AI_NETWORK_MODEL_SIGNATURE,
      .model_datetime    = AI_TOOLS_DATE_TIME,
      
      .compile_datetime  = AI_TOOLS_COMPILE_TIME,
      
      .runtime_revision  = ai_platform_runtime_get_revision(),
      .runtime_version   = ai_platform_runtime_get_version(),

      .tool_revision     = AI_TOOLS_REVISION_ID,
      .tool_version      = {AI_TOOLS_VERSION_MAJOR, AI_TOOLS_VERSION_MINOR,
                            AI_TOOLS_VERSION_MICRO, 0x0},
      .tool_api_version  = AI_STRUCT_INIT,

      .api_version            = ai_platform_api_get_version(),
      .interface_api_version  = ai_platform_interface_api_get_version(),
      
      .n_macc            = 4573803,
      .n_inputs          = 0,
      .inputs            = NULL,
      .n_outputs         = 0,
      .outputs           = NULL,
      .params            = AI_STRUCT_INIT,
      .activations       = AI_STRUCT_INIT,
      .n_nodes           = 0,
      .signature         = 0xe0c07231,
    };

    if (!ai_platform_api_get_network_report(network, &r)) return false;

    *report = r;
    return true;
  }
  return false;
}



AI_API_ENTRY
ai_bool ai_network_get_report(
  ai_handle network, ai_network_report* report)
{
  ai_network* net_ctx = AI_NETWORK_ACQUIRE_CTX(network);

  if (report && net_ctx)
  {
    ai_network_report r = {
      .model_name        = AI_NETWORK_MODEL_NAME,
      .model_signature   = AI_NETWORK_MODEL_SIGNATURE,
      .model_datetime    = AI_TOOLS_DATE_TIME,
      
      .compile_datetime  = AI_TOOLS_COMPILE_TIME,
      
      .runtime_revision  = ai_platform_runtime_get_revision(),
      .runtime_version   = ai_platform_runtime_get_version(),

      .tool_revision     = AI_TOOLS_REVISION_ID,
      .tool_version      = {AI_TOOLS_VERSION_MAJOR, AI_TOOLS_VERSION_MINOR,
                            AI_TOOLS_VERSION_MICRO, 0x0},
      .tool_api_version  = AI_STRUCT_INIT,

      .api_version            = ai_platform_api_get_version(),
      .interface_api_version  = ai_platform_interface_api_get_version(),
      
      .n_macc            = 4573803,
      .n_inputs          = 0,
      .inputs            = NULL,
      .n_outputs         = 0,
      .outputs           = NULL,
      .map_signature     = AI_MAGIC_SIGNATURE,
      .map_weights       = AI_STRUCT_INIT,
      .map_activations   = AI_STRUCT_INIT,
      .n_nodes           = 0,
      .signature         = 0xe0c07231,
    };

    if (!ai_platform_api_get_network_report(network, &r)) return false;

    *report = r;
    return true;
  }
  return false;
}


AI_API_ENTRY
ai_error ai_network_get_error(ai_handle network)
{
  return ai_platform_network_get_error(network);
}


AI_API_ENTRY
ai_error ai_network_create(
  ai_handle* network, const ai_buffer* network_config)
{
  return ai_platform_network_create(
    network, network_config, 
    AI_CONTEXT_OBJ(&AI_NET_OBJ_INSTANCE),
    AI_TOOLS_API_VERSION_MAJOR, AI_TOOLS_API_VERSION_MINOR, AI_TOOLS_API_VERSION_MICRO);
}


AI_API_ENTRY
ai_error ai_network_create_and_init(
  ai_handle* network, const ai_handle activations[], const ai_handle weights[])
{
  ai_error err;
  ai_network_params params;

  err = ai_network_create(network, AI_NETWORK_DATA_CONFIG);
  if (err.type != AI_ERROR_NONE) {
    return err;
  }
  
  if (ai_network_data_params_get(&params) != true) {
    err = ai_network_get_error(*network);
    return err;
  }
#if defined(AI_NETWORK_DATA_ACTIVATIONS_COUNT)
  /* set the addresses of the activations buffers */
  for (ai_u16 idx=0; activations && idx<params.map_activations.size; idx++) {
    AI_BUFFER_ARRAY_ITEM_SET_ADDRESS(&params.map_activations, idx, activations[idx]);
  }
#endif
#if defined(AI_NETWORK_DATA_WEIGHTS_COUNT)
  /* set the addresses of the weight buffers */
  for (ai_u16 idx=0; weights && idx<params.map_weights.size; idx++) {
    AI_BUFFER_ARRAY_ITEM_SET_ADDRESS(&params.map_weights, idx, weights[idx]);
  }
#endif
  if (ai_network_init(*network, &params) != true) {
    err = ai_network_get_error(*network);
  }
  return err;
}


AI_API_ENTRY
ai_buffer* ai_network_inputs_get(ai_handle network, ai_u16 *n_buffer)
{
  if (network == AI_HANDLE_NULL) {
    network = (ai_handle)&AI_NET_OBJ_INSTANCE;
    AI_NETWORK_OBJ(network)->magic = AI_MAGIC_CONTEXT_TOKEN;
  }
  return ai_platform_inputs_get(network, n_buffer);
}


AI_API_ENTRY
ai_buffer* ai_network_outputs_get(ai_handle network, ai_u16 *n_buffer)
{
  if (network == AI_HANDLE_NULL) {
    network = (ai_handle)&AI_NET_OBJ_INSTANCE;
    AI_NETWORK_OBJ(network)->magic = AI_MAGIC_CONTEXT_TOKEN;
  }
  return ai_platform_outputs_get(network, n_buffer);
}


AI_API_ENTRY
ai_handle ai_network_destroy(ai_handle network)
{
  return ai_platform_network_destroy(network);
}


AI_API_ENTRY
ai_bool ai_network_init(
  ai_handle network, const ai_network_params* params)
{
  ai_network* net_ctx = AI_NETWORK_OBJ(ai_platform_network_init(network, params));
  ai_bool ok = true;

  if (!net_ctx) return false;
  ok &= network_configure_weights(net_ctx, params);
  ok &= network_configure_activations(net_ctx, params);

  ok &= ai_platform_network_post_init(network);

  return ok;
}


AI_API_ENTRY
ai_i32 ai_network_run(
  ai_handle network, const ai_buffer* input, ai_buffer* output)
{
  return ai_platform_network_process(network, input, output);
}


AI_API_ENTRY
ai_i32 ai_network_forward(ai_handle network, const ai_buffer* input)
{
  return ai_platform_network_process(network, input, NULL);
}



#undef AI_NETWORK_MODEL_SIGNATURE
#undef AI_NET_OBJ_INSTANCE
#undef AI_TOOLS_DATE_TIME
#undef AI_TOOLS_COMPILE_TIME

