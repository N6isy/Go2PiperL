#pragma once
#include <Eigen/Dense>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

class MlpPolicy {
public:
    struct Layer {
        Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> W;
        Eigen::VectorXf b;
        uint32_t activation = 0; // 0=LINEAR, 1=ELU(alpha=1.0)
    };

    void load(const std::string& path) {
        std::ifstream f(path, std::ios::binary);
        if (!f) throw std::runtime_error("Cannot open policy bin: " + path);
        char magic[4];
        f.read(magic, 4);
        if (std::string(magic, 4) != "G2RL") throw std::runtime_error("Invalid policy magic");
        uint32_t ver = 0, n_layers = 0;
        f.read(reinterpret_cast<char*>(&ver), 4);
        f.read(reinterpret_cast<char*>(&n_layers), 4);
        if (ver != 1 || n_layers == 0 || n_layers > 16) throw std::runtime_error("Unsupported policy header");
        layers_.clear();
        layers_.resize(n_layers);
        for (uint32_t i = 0; i < n_layers; ++i) {
            uint32_t out_d = 0, in_d = 0, act = 0;
            f.read(reinterpret_cast<char*>(&out_d), 4);
            f.read(reinterpret_cast<char*>(&in_d), 4);
            f.read(reinterpret_cast<char*>(&act), 4);
            layers_[i].W.resize(out_d, in_d);
            layers_[i].b.resize(out_d);
            layers_[i].activation = act;
            f.read(reinterpret_cast<char*>(layers_[i].W.data()), static_cast<std::streamsize>(out_d * in_d * sizeof(float)));
            f.read(reinterpret_cast<char*>(layers_[i].b.data()), static_cast<std::streamsize>(out_d * sizeof(float)));
        }
        if (!f) throw std::runtime_error("Truncated policy bin: " + path);
        in_dim_ = static_cast<int>(layers_.front().W.cols());
        out_dim_ = static_cast<int>(layers_.back().W.rows());
        buf_.resize(n_layers);
        for (size_t i = 0; i < n_layers; ++i) buf_[i].resize(layers_[i].b.size());
    }

    int in_dim() const { return in_dim_; }
    int out_dim() const { return out_dim_; }

    const Eigen::VectorXf& forward(const Eigen::VectorXf& x) {
        const Eigen::VectorXf* cur = &x;
        for (size_t i = 0; i < layers_.size(); ++i) {
            buf_[i].noalias() = layers_[i].W * (*cur) + layers_[i].b;
            if (layers_[i].activation == 1) {
                for (int j = 0; j < buf_[i].size(); ++j) {
                    if (buf_[i][j] < 0.0f) buf_[i][j] = std::expm1(buf_[i][j]);
                }
            }
            cur = &buf_[i];
        }
        return *cur;
    }

private:
    std::vector<Layer> layers_;
    std::vector<Eigen::VectorXf> buf_;
    int in_dim_ = 0;
    int out_dim_ = 0;
};
