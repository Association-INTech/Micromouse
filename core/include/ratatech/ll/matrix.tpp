#pragma once

#include "ratatech/ll/matrix.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <numeric>
#include <optional>
#include <ranges>
#include <utility>

namespace ratatech::ll {

template <size_t M, size_t N> constexpr Matrix<M, N>::Matrix(std::initializer_list<float> values) {
    assert(values.size() <= M * N);
    std::copy(values.begin(), values.end(), data_.begin());
}

template <size_t M, size_t N>
constexpr Matrix<M, N>::Matrix(std::initializer_list<std::initializer_list<float>> rows) {
    assert(rows.size() == M);
    for (const auto &[i, row] : std::views::enumerate(rows)) {
        assert(row.size() == N);
        for (const auto &[j, value] : std::views::enumerate(row)) {
            data_[i * N + j] = value;
        }
    }
}

template <size_t M, size_t N> Matrix<M, N> &Matrix<M, N>::operator+=(const Matrix &o) {
    for (std::size_t i = 0; i < M * N; ++i)
        data_[i] += o.data_[i];
    return *this;
}

template <size_t M, size_t N> Matrix<M, N> Matrix<M, N>::operator+(const Matrix &o) const {
    Matrix mat;
    for (std::size_t i = 0; i < M * N; ++i)
        mat.data_[i] = data_[i] + o.data_[i];
    return mat;
}

template <size_t M, size_t N> Matrix<M, N> &Matrix<M, N>::operator-=(const Matrix &o) {
    for (std::size_t i = 0; i < M * N; ++i)
        data_[i] -= o.data_[i];
    return *this;
}

template <size_t M, size_t N> Matrix<M, N> Matrix<M, N>::operator-(const Matrix &o) const {
    Matrix mat;
    for (std::size_t i = 0; i < M * N; ++i)
        mat.data_[i] = data_[i] - o.data_[i];
    return mat;
}

template <size_t M, size_t N> Matrix<M, N> &Matrix<M, N>::operator*=(const Matrix &o) {
    for (std::size_t i = 0; i < M * N; ++i)
        data_[i] = data_[i] * o.data_[i];
    return *this;
}

template <size_t M, size_t N> Matrix<M, N> Matrix<M, N>::operator*(const Matrix &o) const {
    Matrix mat;
    for (std::size_t i = 0; i < M * N; ++i)
        mat.data_[i] = data_[i] * o.data_[i];
    return mat;
}

template <size_t M, size_t N> Matrix<M, N> &Matrix<M, N>::operator/=(float s) {
    for (std::size_t i = 0; i < M * N; ++i)
        data_[i] /= s;
    return *this;
}

template <size_t M, size_t N> Matrix<M, N> Matrix<M, N>::operator/(float s) const {
    Matrix mat;
    for (std::size_t i = 0; i < M * N; ++i)
        mat.data_[i] = data_[i] / s;
    return mat;
}

template <size_t M, size_t N> Matrix<M, N> &Matrix<M, N>::operator*=(float s) {
    for (std::size_t i = 0; i < M * N; ++i)
        data_[i] *= s;
    return *this;
}

template <size_t M, size_t N> Matrix<M, N> Matrix<M, N>::operator*(float s) const {
    Matrix mat;
    for (std::size_t i = 0; i < M * N; ++i)
        mat.data_[i] = data_[i] * s;
    return mat;
}

template <size_t M, size_t N>
template <size_t P>
constexpr Matrix<M, P> Matrix<M, N>::matmul(const Matrix<N, P> &other) const {
    Matrix<M, P> out{};
    for (size_t i = 0; i < M; ++i) {
        for (size_t j = 0; j < P; ++j) {
            for (size_t k = 0; k < N; ++k) {
                out[i, j] += (*this)[i, k] * other[k, j];
            }
        }
    }
    return out;
}

template <size_t M, size_t N>
template <size_t P>
constexpr Matrix<M, P> Matrix<M, N>::matmul_transposed(const Matrix<P, N> &other) const {
    Matrix<M, P> out{};
    for (size_t i = 0; i < M; ++i) {
        for (size_t j = 0; j < P; ++j) {
            for (size_t k = 0; k < N; ++k) {
                out[i, j] += (*this)[i, k] * other[j, k];
            }
        }
    }
    return out;
}

template <size_t M, size_t N>
template <size_t P>
constexpr Matrix<N, P> Matrix<M, N>::transposed_matmul(const Matrix<M, P> &other) const {
    Matrix<N, P> out{};
    for (size_t i = 0; i < N; ++i) {
        for (size_t j = 0; j < P; ++j) {
            for (size_t k = 0; k < M; ++k) {
                out[i, j] += (*this)[k, i] * other[k, j];
            }
        }
    }
    return out;
}

template <size_t M, size_t N>
constexpr float Matrix<M, N>::item() const
    requires(M == 1 && N == 1)
{
    return data_[0];
}

template <size_t M, size_t N>
constexpr std::optional<Matrix<N, N>> Matrix<M, N>::inverse() const
    requires(M == N)
{
    auto A{*this};
    auto B{eye<N>()};

    for (std::size_t j = 0; j < N; ++j) {

        // find the max of the column
        std::size_t k{j};
        for (std::size_t i = j + 1; i < N; ++i) {
            if (std::abs(A[i, j]) > std::abs(A[k, j])) {
                k = i;
            }
        }

        float pivot_value{A[k, j]};
        if (std::abs(pivot_value) < 1e-9) {
            // did not find a pivot so no inverse can be found
            return std::nullopt;
        }

        // swap the lines
        if (k != j) {
            for (std::size_t c = 0; c < N; ++c) {
                std::swap(A[k, c], A[j, c]);
                std::swap(B[k, c], B[j, c]);
            }
        }

        // normalize pivot row
        for (std::size_t c{j}; c < N; ++c) {
            A[j, c] /= pivot_value;
        }
        for (std::size_t c{0}; c < N; ++c) {
            B[j, c] /= pivot_value;
        }

        // eliminate column j for the other rows
        for (std::size_t i{0}; i < N; ++i) {
            if (i == j) {
                continue;
            }

            float factor{A[i, j]};
            if (factor == 0.0f) {
                continue;
            }

            for (std::size_t c{j}; c < N; ++c) {
                A[i, c] -= factor * A[j, c];
            }
            for (std::size_t c{0}; c < N; ++c) {
                B[i, c] -= factor * B[j, c];
            }
        }
    }

    return B;
}

template <size_t N> constexpr Matrix<N, N> diag(const float (&values)[N]) {
    Matrix<N, N> mat{};
    for (std::size_t i{0}; i < N; ++i) {
        mat[i, i] = values[i];
    }
    return mat;
}

template <size_t N> constexpr Matrix<N, N> eye() {
    Matrix<N, N> mat{};
    for (std::size_t i{0}; i < N; ++i) {
        mat[i, i] = 1.0f;
    }
    return mat;
}

// just uses std::cos and std::sin for now
// TODO will be using CORDIC when using the STM32
static constexpr Matrix<2, 1> cos_sin(float theta) { return {std::cos(theta), std::sin(theta)}; }

static constexpr Matrix<2, 2> rotation(float theta) {
    auto [c, s]{cos_sin(theta).data()};
    return {
        {c, -s},
        {s, c},
    };
}

} // namespace ratatech::ll
