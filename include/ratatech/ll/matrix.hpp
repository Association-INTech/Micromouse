#pragma once

#include <array>
#include <cstddef>
#include <initializer_list>
#include <optional>

namespace ratatech::ll {

template <size_t M, size_t N> class Matrix {
    std::array<float, M * N> data_{};

  public:
    constexpr Matrix() = default;
    constexpr Matrix(std::initializer_list<float> values);
    constexpr Matrix(std::initializer_list<std::initializer_list<float>> rows);

    constexpr auto &data() { return data_; }
    constexpr auto &data() const { return data_; }
    constexpr float &operator[](size_t i) { return data_[i]; }
    constexpr float operator[](size_t i) const { return data_[i]; }
    constexpr float &operator[](size_t i, size_t j) { return data_[i * N + j]; }
    constexpr float operator[](size_t i, size_t j) const { return data_[i * N + j]; }
    Matrix &operator+=(const Matrix &o);
    Matrix operator+(const Matrix &o) const;
    Matrix &operator-=(const Matrix &o);
    Matrix operator-(const Matrix &o) const;
    Matrix &operator*=(const Matrix &o);
    Matrix operator*(const Matrix &o) const;
    Matrix &operator/=(const Matrix &o);
    Matrix operator/(const Matrix &o) const;
    Matrix &operator*=(float s);
    Matrix operator*(float s) const;
    Matrix &operator/=(float s);
    Matrix operator/(float s) const;

    template <size_t P> constexpr Matrix<M, P> matmul(const Matrix<N, P> &other) const;
    template <size_t P> constexpr Matrix<M, P> matmul_transposed(const Matrix<P, N> &other) const;
    template <size_t P> constexpr Matrix<N, P> transposed_matmul(const Matrix<M, P> &other) const;

    constexpr float item() const
        requires(M == 1 && N == 1);

    constexpr std::optional<Matrix<N, N>> inverse() const
        requires(M == N);
};

template <size_t N> constexpr Matrix<N, N> diag(const float (&values)[N]);
template <size_t N> constexpr Matrix<N, N> eye();

static constexpr Matrix<2, 1> cos_sin(float theta);
static constexpr Matrix<2, 2> rotation(float theta);

} // namespace ratatech::ll

#include "ratatech/ll/matrix.tpp"
