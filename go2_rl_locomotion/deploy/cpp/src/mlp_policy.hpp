#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

class EigenMlpPolicy {
public:
  using RowMat = Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

  void load(const std::string& bin_path) {
    std::ifstream ifs(bin_path, std::ios::binary);
    if (!ifs) throw std::runtime_error("Cannot open MLP bin: " + bin_path);
    char magic[4];
    ifs.read(magic, 4);
    if (std::string(magic, 4) != "G2ML") throw std::runtime_error("Bad MLP magic");
    uint32_t ver = 0, n_layers = 0;
    ifs.read(reinterpret_cast<char*>(&ver), 4);
    ifs.read(reinterpret_cast<char*>(&n_layers), 4);
    if (ver != 1 || n_layers == 0 || n_layers > 16) throw std::runtime_error("Unsupported MLP header");

    weights_.clear();
    biases_.clear();
    bufs_.clear();
    for (uint32_t i = 0; i < n_layers; ++i) {
      uint32_t out_d = 0, in_d = 0;
      ifs.read(reinterpret_cast<char*>(&out_d), 4);
      ifs.read(reinterpret_cast<char*>(&in_d), 4);
      RowMat W(out_d, in_d);
      Eigen::VectorXf b(out_d);
      ifs.read(reinterpret_cast<char*>(W.data()), sizeof(float) * out_d * in_d);
      ifs.read(reinterpret_cast<char*>(b.data()), sizeof(float) * out_d);
      if (!ifs) throw std::runtime_error("Truncated MLP weights");
      weights_.push_back(std::move(W));
      biases_.push_back(std::move(b));
      bufs_.emplace_back(out_d);
    }
    in_dim_ = static_cast<int>(weights_.front().cols());
    out_dim_ = static_cast<int>(weights_.back().rows());
  }

  int in_dim() const { return in_dim_; }
  int out_dim() const { return out_dim_; }

  void infer(const float* obs_in, float* act_out) {
    Eigen::Map<const Eigen::VectorXf> x0(obs_in, in_dim_);
    for (size_t i = 0; i < weights_.size(); ++i) {
      if (i == 0) bufs_[0].noalias() = weights_[0] * x0 + biases_[0];
      else        bufs_[i].noalias() = weights_[i] * bufs_[i - 1] + biases_[i];
      if (i + 1 < weights_.size()) {
        auto& v = bufs_[i];
        for (Eigen::Index k = 0; k < v.size(); ++k) {
          if (v[k] < 0.0f) v[k] = std::expm1(v[k]);
        }
      }
    }
    const auto& y = bufs_.back();
    for (int i = 0; i < out_dim_; ++i) act_out[i] = y[i];
  }

  float verify_vectors(const std::string& vec_path) {
    std::ifstream ifs(vec_path, std::ios::binary);
    if (!ifs) throw std::runtime_error("Cannot open verify_vectors: " + vec_path);
    char magic[4];
    ifs.read(magic, 4);
    if (std::string(magic, 4) != "G2VT") throw std::runtime_error("Bad verify magic");
    uint32_t n = 0, idim = 0, odim = 0;
    ifs.read(reinterpret_cast<char*>(&n), 4);
    ifs.read(reinterpret_cast<char*>(&idim), 4);
    ifs.read(reinterpret_cast<char*>(&odim), 4);
    if (static_cast<int>(idim) != in_dim_ || static_cast<int>(odim) != out_dim_) {
      throw std::runtime_error("Verify vector dim mismatch");
    }
    std::vector<float> xs(n * idim), ys(n * odim), pred(odim);
    ifs.read(reinterpret_cast<char*>(xs.data()), sizeof(float) * xs.size());
    ifs.read(reinterpret_cast<char*>(ys.data()), sizeof(float) * ys.size());
    float max_err = 0.0f;
    for (uint32_t i = 0; i < n; ++i) {
      infer(xs.data() + i * idim, pred.data());
      for (uint32_t j = 0; j < odim; ++j) {
        max_err = std::max(max_err, std::fabs(pred[j] - ys[i * odim + j]));
      }
    }
    return max_err;
  }

private:
  std::vector<RowMat> weights_;
  std::vector<Eigen::VectorXf> biases_;
  std::vector<Eigen::VectorXf> bufs_;
  int in_dim_ = 0;
  int out_dim_ = 0;
};
