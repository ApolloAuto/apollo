/******************************************************************************
 * Copyright 2023 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

#include "modules/prediction_plugin/semantic_lstm_pedestrian_tensorrt/semantic_lstm_pedestrian_tensorrt.h"

#include <cxxabi.h>

#include <cstring>
#include <fstream>

#include <NvInferVersion.h>
#include <cuda_runtime_api.h>

#include "modules/prediction/proto/prediction_conf.pb.h"

#include "cyber/common/file.h"

namespace apollo {
namespace prediction {

namespace {

#if NV_TENSORRT_MAJOR >= 10
// Local adaptation: TensorRT 10 removed the implicit binding array and the
// getNbBindings()/getBindingIndex() query API, which these plugins (written
// against TensorRT 8) rely on. Resolve the same information through the I/O
// tensor name list, keeping "binding index" == buffers_ index.
int TrtNbBindings(const nvinfer1::ICudaEngine* engine) {
    return engine->getNbIOTensors();
}

int TrtBindingIndex(const nvinfer1::ICudaEngine* engine, const char* name) {
    const int nb = engine->getNbIOTensors();
    for (int i = 0; i < nb; ++i) {
        if (std::strcmp(engine->getIOTensorName(i), name) == 0) {
            return i;
        }
    }
    return -1;
}
#else
int TrtNbBindings(const nvinfer1::ICudaEngine* engine) {
    return engine->getNbBindings();
}

int TrtBindingIndex(const nvinfer1::ICudaEngine* engine, const char* name) {
    return engine->getBindingIndex(name);
}
#endif

}  // namespace

bool SemanticLstmPedestrianTensorrt::LoadModel() {
    std::ifstream engine_file(model_path_, std::ios::binary);
    engine_file.seekg(0, std::ifstream::end);
    int64_t engine_size = engine_file.tellg();
    ACHECK(engine_size > 0);
    engine_file.seekg(0, std::ifstream::beg);

    void* engine_blob = malloc(engine_size);
    engine_file.read(reinterpret_cast<char*>(engine_blob), engine_size);

    runtime_ = nvinfer1::createInferRuntime(rt_gLogger);
    if (!runtime_) {
        AERROR << "create runtime failed";
        return false;
    }

    engine_ = runtime_->deserializeCudaEngine(engine_blob, engine_size);
    if (!engine_) {
        AERROR << "create engine failed";
        return false;
    }

    context_ = engine_->createExecutionContext();
    if (!context_) {
        AERROR << "create context failed";
        return false;
    }
    // check model input output
    ACHECK(TrtNbBindings(engine_) == 4);

    input_image_index_ = TrtBindingIndex(engine_, INPUT_IMAGE_NAME);
    input_obstacle_pos_index_ = TrtBindingIndex(engine_, INPUT_OBSTACLE_POS_NAME);
    input_obstacle_pos_step_index_ = TrtBindingIndex(engine_, INPUT_OBSTACLE_POS_STEP_NAME);
    output_index_ = TrtBindingIndex(engine_, OUTPUT_NAME);

    buffers_ = std::vector<void*>{nullptr, nullptr, nullptr, nullptr};

    // size based on the shape of model input and output
    cudaMalloc(&buffers_[input_image_index_], 1 * 3 * 224 * 224 * sizeof(float));
    cudaMalloc(&buffers_[input_obstacle_pos_index_], 1 * 20 * 2 * sizeof(float));
    cudaMalloc(&buffers_[input_obstacle_pos_step_index_], 1 * 20 * 2 * sizeof(float));
    cudaMalloc(&buffers_[output_index_], 1 * 30 * 2 * sizeof(float));

    cudaStreamCreate(&stream_);

    return true;
}

bool SemanticLstmPedestrianTensorrt::Inference(
        const std::vector<void*>& input_buffer,
        unsigned int input_size,
        std::vector<void*>* output_buffer,
        unsigned int output_size) {
    ACHECK(input_size == input_buffer.size() && input_size == 3);
    ACHECK(output_size == output_buffer->size() && output_size == 1);

    if (init_ == 0) {
        Init();
    }

    // ensure thread safe for inference
    std::lock_guard<std::mutex> lck(mtx);

    cudaMemcpyAsync(
            buffers_[input_image_index_],
            input_buffer[0],
            1 * 3 * 224 * 224 * sizeof(float),
            cudaMemcpyHostToDevice,
            stream_);
    cudaMemcpyAsync(
            buffers_[input_obstacle_pos_index_],
            input_buffer[1],
            1 * 20 * 2 * sizeof(float),
            cudaMemcpyHostToDevice,
            stream_);
    cudaMemcpyAsync(
            buffers_[input_obstacle_pos_step_index_],
            input_buffer[2],
            1 * 20 * 2 * sizeof(float),
            cudaMemcpyHostToDevice,
            stream_);
#if NV_TENSORRT_MAJOR >= 10
    // TensorRT 10: bind every I/O tensor name to its device buffer, then
    // enqueue through enqueueV3 (implicit binding arrays are gone).
    for (int i = 0; i < engine_->getNbIOTensors(); ++i) {
        context_->setTensorAddress(engine_->getIOTensorName(i), buffers_[i]);
    }
    if (!context_->enqueueV3(stream_)) {
        return false;
    }
#else
    if (!context_->enqueueV2(buffers_.data(), stream_, nullptr)) {
        return false;
    }
#endif
    cudaMemcpyAsync(
            (*output_buffer)[0], buffers_[output_index_], 1 * 30 * 2 * sizeof(float), cudaMemcpyDeviceToHost, stream_);
    cudaStreamSynchronize(stream_);
    return true;
}

void SemanticLstmPedestrianTensorrt::Destory() {
    cudaStreamDestroy(stream_);
    cudaFree(buffers_[input_image_index_]);
    cudaFree(buffers_[input_obstacle_pos_index_]);
    cudaFree(buffers_[input_obstacle_pos_step_index_]);
    cudaFree(buffers_[output_index_]);
}

bool SemanticLstmPedestrianTensorrt::Init() {
    // hook: Apollo License Verification: v_apollo_park
    ModelConf model_config;
    int status = 0;

    if (init_ != 0) {
        return true;
    }

    std::string class_name = abi::__cxa_demangle(typeid(*this).name(), 0, 0, &status);
    std::string default_config_path
            = apollo::cyber::plugin_manager::PluginManager::Instance()->GetPluginConfPath<ModelBase>(
                    class_name, "conf/default_conf.pb.txt");

    if (!cyber::common::GetProtoFromFile(default_config_path, &model_config)) {
        AERROR << "Unable to load model conf file: " << default_config_path;
        return false;
    }
    model_path_ = model_config.model_path();
    init_ = 1;

    return LoadModel();
}

}  // namespace prediction
}  // namespace apollo
