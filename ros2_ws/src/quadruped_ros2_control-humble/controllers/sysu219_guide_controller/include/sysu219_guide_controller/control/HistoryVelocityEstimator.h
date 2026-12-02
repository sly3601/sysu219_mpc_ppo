#pragma once

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

namespace sysu219_guide_controller {

class HistoryVelocityEstimator {
public:
    static constexpr std::size_t kFrameWidth = 49;
    static constexpr std::size_t kFrameCount = 30;
    static constexpr const char* kContractId = "sysu219.history_velocity49x30.slow_walk.v1";
    using Frame = std::array<float, kFrameWidth>;
    using Velocity = std::array<float, 2>;

    HistoryVelocityEstimator(Ort::Env& env, const std::filesystem::path& path)
        : session_(env, path.c_str(), sessionOptions()) {
        if (session_.GetInputCount() != 1 || session_.GetOutputCount() != 1)
            throw std::runtime_error("History velocity estimator requires one input and one output");

        Ort::AllocatorWithDefaultOptions allocator;
        const auto input_name = session_.GetInputNameAllocated(0, allocator);
        const auto output_name = session_.GetOutputNameAllocated(0, allocator);
        if (!input_name || !output_name || std::string(input_name.get()) != kInputName ||
            std::string(output_name.get()) != kOutputName)
            throw std::runtime_error("History velocity estimator tensor names must be history and velocity");
        checkTensor(session_.GetInputTypeInfo(0), kInputShape);
        checkTensor(session_.GetOutputTypeInfo(0), kOutputShape);

        const auto metadata = session_.GetModelMetadata();
        const auto contract_id = metadata.LookupCustomMetadataMapAllocated("sysu219.contract_id", allocator);
        if (!contract_id || std::string(contract_id.get()) != kContractId)
            throw std::runtime_error("Wrong SYSU219 history velocity estimator contract");
        const auto contract_hash = metadata.LookupCustomMetadataMapAllocated("sysu219.contract_sha256", allocator);
        if (!contract_hash || std::string(contract_hash.get()) != kContractSha)
            throw std::runtime_error("Wrong SYSU219 history velocity estimator contract SHA-256");
        const auto checkpoint = metadata.LookupCustomMetadataMapAllocated("sysu219.checkpoint_sha256", allocator);
        if (checkpoint) checkpoint_sha_ = checkpoint.get();
        if (checkpoint_sha_.size() != 64 || checkpoint_sha_.find_first_not_of("0123456789abcdef") != std::string::npos)
            throw std::runtime_error("Missing or invalid history velocity estimator checkpoint SHA-256");

        input_ = Ort::Value::CreateTensor<float>(
            memory_, history_.data(), history_.size(), kInputShape.data(), kInputShape.size());
        output_ = Ort::Value::CreateTensor<float>(
            memory_, velocity_.data(), velocity_.size(), kOutputShape.data(), kOutputShape.size());
        infer();  // Initialize the execution path outside the control loop.
    }

    HistoryVelocityEstimator(const HistoryVelocityEstimator&) = delete;
    HistoryVelocityEstimator& operator=(const HistoryVelocityEstimator&) = delete;
    HistoryVelocityEstimator(HistoryVelocityEstimator&&) = delete;
    HistoryVelocityEstimator& operator=(HistoryVelocityEstimator&&) = delete;

    const std::string& checkpointSha() const noexcept { return checkpoint_sha_; }

    void reset() noexcept { seeded_ = false; }

    // At 50 Hz, append q, dq, projected gravity, gyro, previous sent q target,
    // velocity command, and FR/FL/RR/RL phase. The ONNX batch is oldest to newest.
    Velocity update(const Frame& frame) {
        if (!allFinite(frame))
            throw std::runtime_error("Nonfinite history velocity estimator input");
        if (!seeded_) {
            for (std::size_t row = 0; row < kFrameCount; ++row)
                std::copy(frame.begin(), frame.end(), history_.begin() + row * kFrameWidth);
            seeded_ = true;
        } else {
            std::copy(history_.begin() + kFrameWidth, history_.end(), history_.begin());
            std::copy(frame.begin(), frame.end(), history_.end() - kFrameWidth);
        }
        infer();
        return velocity_;
    }

private:
    static constexpr const char* kContractSha =
        "a6a2bec07fcff664649457e98460066b193ae4101d3908be19aa2f184171d7c3";
    static constexpr const char* kInputName = "history";
    static constexpr const char* kOutputName = "velocity";
    static constexpr std::array<std::int64_t, 3> kInputShape{1, kFrameCount, kFrameWidth};
    static constexpr std::array<std::int64_t, 2> kOutputShape{1, 2};

    static Ort::SessionOptions sessionOptions() {
        Ort::SessionOptions options;
        options.SetIntraOpNumThreads(1);
        options.SetInterOpNumThreads(1);
        options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_DISABLE_ALL);
        return options;
    }

    template<std::size_t Rank>
    static void checkTensor(const Ort::TypeInfo& type, const std::array<std::int64_t, Rank>& expected_shape) {
        if (type.GetONNXType() != ONNX_TYPE_TENSOR)
            throw std::runtime_error("History velocity estimator expects tensor I/O");
        const auto info = type.GetTensorTypeAndShapeInfo();
        if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
            info.GetShape() != std::vector<std::int64_t>(expected_shape.begin(), expected_shape.end()))
            throw std::runtime_error("History velocity estimator tensor shape or type mismatch");
    }

    template<std::size_t Size>
    static bool allFinite(const std::array<float, Size>& values) {
        return std::all_of(values.begin(), values.end(), [](float value) { return std::isfinite(value); });
    }

    void infer() {
        constexpr std::array<const char*, 1> inputs{kInputName}, outputs{kOutputName};
        session_.Run(Ort::RunOptions{nullptr}, inputs.data(), &input_, 1, outputs.data(), &output_, 1);
        if (!allFinite(velocity_))
            throw std::runtime_error("Nonfinite history velocity estimator output");
    }

    Ort::Session session_;
    Ort::MemoryInfo memory_ = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    std::array<float, kFrameCount * kFrameWidth> history_{};
    Velocity velocity_{};
    Ort::Value input_{nullptr}, output_{nullptr};
    std::string checkpoint_sha_;
    bool seeded_ = false;
};

}  // namespace sysu219_guide_controller
